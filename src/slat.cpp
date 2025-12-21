#include <SFML/Graphics/CircleShape.hpp>
#include <SFML/Graphics/Color.hpp>
#include <SFML/Graphics/PrimitiveType.hpp>
#include <SFML/Graphics/RenderTarget.hpp>
#include <SFML/Graphics/RenderWindow.hpp>
#include <SFML/System/Angle.hpp>
#include <SFML/System/Vector2.hpp>
#include <SFML/Window/Keyboard.hpp>
#include <SFML/Window/Mouse.hpp>
#include <SFML/Window/VideoMode.hpp>
#include <bits/types/cookie_io_functions_t.h>
#include <cassert>
#include <cmath>
#include <ctime>
#include <functional>
#include <memory>
#include <queue>
#include <random>
#include <vector>

using JointID = size_t;
using LinkID = size_t;

struct Link
{
    Link(JointID jointA, JointID jointB, float length) : a(jointA), b(jointB), length(length) {}

    JointID a;
    JointID b;
    float length;
};

struct Joint
{
    Joint(float radius) : radius(radius)
    {
        circ.setOrigin({radius, radius});
        circ.setRadius(radius);
    }

    size_t degree() const { return links.size(); }

    std::vector<LinkID> links;
    sf::Vector2f pos;
    sf::Vector2f plantedPos;
    sf::CircleShape circ;
    bool planted = false;
    const float radius;
};

/**
 * @brief	A Self-Locomoted Articulated Tree (SLAT).
 */
class Slat
{
public:
    /**
     * @brief	Construct a new Slat object.
     * @param	radius	    Radius of the first joint.
     * @param	position	Position of the first joint.
     * @note    Root joint's ID is 0.
     */
    Slat(float radius, sf::Vector2f position) : mRng(time(nullptr))
    {
        mJoints.emplace_back(radius);
        mJoints[0].pos = position;
    }

    /**
     * @brief	Draw the Slat to an SFML window.
     * @param	window	SFML window to draw to.
     */
    void draw(sf::RenderWindow *window)
    {
        // Draw links
        for (auto &link : mLinks)
        {
            sf::VertexArray line(sf::PrimitiveType::Lines, 2);
            line[0].position = mJoints[link.a].pos;
            line[1].position = mJoints[link.b].pos;
            window->draw(line);
        }

        // Draw joints
        for (auto &joint : mJoints)
        {
            joint.circ.setOutlineThickness(2.f);
            joint.circ.setOutlineColor(mOutlineColor);
            joint.circ.setFillColor(joint.planted ? mPlantedColor : mCircleColor);
            joint.circ.setPosition(joint.pos);
            window->draw(joint.circ);
        }
    }

    /**
     * @brief	Link two joints.
     * @param	neighbourID	Joint ID if the joint to attach to.
     * @param	endRadius   Radius of new joint.
     * @param	linkLength	Length of the link.
     * @param	linkAngle	Angle of the link from the neighbour.
     * @return	JointID	ID of the new joint.
     */
    JointID addJoint(JointID neighbourID, float endRadius, float linkLength, sf::Angle linkAngle)
    {
        assert(neighbourID < mJoints.size());

        // Create new joint
        JointID newJointID = mJoints.size();
        mJoints.emplace_back(endRadius);

        // Create link
        LinkID linkID = mLinks.size();
        mLinks.emplace_back(neighbourID, newJointID, linkLength);

        // Get both joints
        Joint &neighbour = mJoints[neighbourID];
        Joint &newJoint = mJoints[newJointID];

        // Add link to adjacency lists
        neighbour.links.push_back(linkID);
        newJoint.links.push_back(linkID);

        // Compute position of endjoint
        newJoint.pos = neighbour.pos + linkLength * sf::Vector2f(cos(linkAngle.asRadians()),
                                                                 sin(linkAngle.asRadians()));

        return newJointID;
    }

    /**
     * @brief	Get the joint ID of the joint at a position if it exists.
     * @param	targetPos	Target position to search for a joint at.
     * @return	int	        Joint ID of the found joint, -1 otherwise.
     */
    int getJointAt(sf::Vector2f targetPos)
    {
        for (JointID i = 0; i < mJoints.size(); i++)
        {
            const sf::Vector2f pos = mJoints[i].pos;
            const float r = mJoints[i].radius;
            if ((pos - targetPos).lengthSquared() < r * r)
            {
                return (int)i;
            }
        }

        return -1;
    }

    /**
     * @brief	Set the colors used to draw the Slat.
     * @param	outlineColor    Joint outline color.
     * @param	circleColor     Non-planted joint fill color.
     * @param	plantedColor    Planted joint fill color.
     */
    void setColors(sf::Color outlineColor, sf::Color circleColor, sf::Color plantedColor)
    {
        mCircleColor = circleColor;
        mOutlineColor = outlineColor;
        mPlantedColor = plantedColor;
    }

    /**
     * @brief	Toggle planted state of a given joint (must be a leaf).
     * @param	jointID	ID of the joint to toggle.
     */
    void togglePlanted(JointID jointID)
    {
        assert(jointID < mJoints.size());
        if (mJoints[jointID].degree() > 1) return;

        Joint &joint = mJoints[jointID];
        joint.planted = !joint.planted;
        if (joint.planted)
        {
            joint.plantedPos = joint.pos;
        }
    }

    /**
     * @brief	Restores a link between two joints.
     * @param	anchorID	Joint ID of the anchor (the joint that doesn't move).
     * @param	targetID	Joint ID of the target (the joint that moves).
     * @param	length	    Target length between anchor and target joints.
     */
    void restoreLink(JointID anchorID, JointID targetID, float length)
    {
        assert(anchorID < mJoints.size());
        assert(targetID < mJoints.size());
        const Joint &anchor = mJoints[anchorID];
        Joint &target = mJoints[targetID];

        sf::Vector2f d = target.pos - anchor.pos;
        target.pos = anchor.pos + length * d.normalized();
    }

    /**
     * @def Anchor:         A vertex that is degree larger than 2 or degree 1 and planted.
     * @def Chain:          A path from a planted leaf to the end effector.
     * @def Tree core:      C(T): Subtree resulting from the union of all chains.
     * @def Loose branch:   A tree in the forest T-C(T).
     * @def Loose root:     Vertex in T that is a leaf of a loose branch with parent in C(T).
     * @def Layer n:        Set of vertices in C(T) with n-1 anchors in the path to end effector.
     *                      End effector is the only vertex in layer 0.
     * @def Layer boundary: The set of all anchors with degree > 1 and the end effector.
     */
    void move(JointID endEffectorID, sf::Vector2f targetPos)
    {
        assert(endEffectorID < mJoints.size());

        // * STAGE 1: Build parent and children adjacency representations

        // Joint -> parent and Joint -> children representations with end effector as root
        std::vector<std::pair<JointID, float>> jointToParent(mJoints.size());
        std::vector<std::vector<std::pair<JointID, float>>> jointToChildren(mJoints.size());

        // BFS to build data structures
        std::queue<JointID> q;
        q.push(endEffectorID);
        std::vector<bool> visited(mJoints.size(), false);
        visited[endEffectorID] = true;
        while (!q.empty())
        {
            JointID parentID = q.front();
            q.pop();
            assert(visited[parentID]);

            // Queue children to be searched
            assert(jointToChildren[parentID].empty());
            for (LinkID linkID : mJoints[parentID].links)
            {
                const Link &link = mLinks[linkID];
                JointID childID = (link.a == parentID) ? link.b : link.a;
                if (visited[childID]) continue;

                // Update parent-child relationship in data structures
                jointToParent[childID] = {parentID, link.length};
                jointToChildren[parentID].push_back({childID, link.length});

                visited[childID] = true;
                q.push(childID);
            }
        }

        // * STAGE 2: Find core and loose roots

        // Joint to in-core look up table
        std::vector<bool> inCore(mJoints.size(), false);
        inCore[endEffectorID] = true;

        // Vector of all loose roots
        std::vector<JointID> looseRoots;
        looseRoots.reserve(mJoints.size());

        // DFS to find core and loose roots
        std::function<void(JointID)> DFS = [&](JointID parentID)
        {
            const Joint &parent = mJoints[parentID];

            // Base case is when a planted leaf is reached
            if (parent.planted)
            {
                assert(parent.degree() == 1);
                inCore[parentID] = true;
            }

            // Search children
            for (auto &p : jointToChildren[parentID])
            {
                JointID childID = p.first;
                DFS(childID);

                // If child is in the core, parent must be part of a chain, thus also in the core
                if (inCore[childID])
                {
                    inCore[parentID] = true;
                }
            }

            // Check if any children are loose roots
            if (inCore[parentID])
            {
                for (auto &p : jointToChildren[parentID])
                {
                    JointID childID = p.first;
                    if (!inCore[childID])
                    {
                        looseRoots.push_back(childID);
                    }
                }
            }
        };
        DFS(endEffectorID);

        // * STAGE 3: Build parent -> children representation for the core
        std::vector<std::vector<JointID>> jointToChildrenCore(mJoints.size());
        for (JointID parentID = 0; parentID < mJoints.size(); parentID++)
        {
            if (!inCore[parentID]) continue;
            jointToChildrenCore[parentID].reserve(jointToChildren[parentID].size());
            for (auto &p : jointToChildren[parentID])
            {
                JointID childID = p.first;
                if (inCore[childID])
                {
                    jointToChildrenCore[parentID].push_back(childID);
                }
            }
        }

        // * STAGE 4: Find layers and anchors

        // Maps a layer to a vector of all the anchors in that layer
        std::vector<std::vector<JointID>> layerToAnchors;

        // Maps a joint ID to the layer it's in (if in the tree core)
        std::vector<int> jointToLayer(mJoints.size(), -1);
        jointToLayer[endEffectorID] = 0;

        // Joint to layer-boundary look up table
        std::vector<bool> inLayerBoundary(mJoints.size(), false);
        inLayerBoundary[endEffectorID] = true;

        // BFS to build data structures
        q = std::queue<JointID>();
        q.push(endEffectorID);
        while (!q.empty())
        {
            JointID parentID = q.front();
            q.pop();
            assert(inCore[parentID]);
            const Joint &parent = mJoints[parentID];

            // Check for anchor
            int layer = jointToLayer[parentID];
            assert(layer >= 0);
            size_t numCoreChildren = jointToChildrenCore[parentID].size();
            bool isAnchor = (numCoreChildren > 1 || parent.planted) && parentID != endEffectorID;
            if (isAnchor)
            {
                layer++;
                if (layer >= static_cast<int>(layerToAnchors.size()))
                {
                    layerToAnchors.resize(layer + 1);
                }
                assert(layer < layerToAnchors.size());
                layerToAnchors[layer].push_back(parentID);
                inLayerBoundary[parentID] = true;
            }

            // Queue children to be searched
            for (JointID childID : jointToChildrenCore[parentID])
            {
                jointToLayer[childID] = layer;
                q.push(childID);
            }
        }

        // TODO: Put above in another function and just return these:
        // jointToChildren;
        // inCore;
        // layerToAnchors;
        // jointToParent;
        // looseRoots;

        // TODO: FABRIK on multiple roots and one end effector:
        // Iterate:
        //   Forward pass:
        //     Place end effector to target position
        //     BFS and pull C(T) toward end effector FABRIK style (jointToChildren, inCore)
        //   Backward pass:
        //     For each layer L from highest to lowest (layerToAnchors):
        //       For each anchor A in this layer:
        //         If A is a planted leaf then set A.pos = A.plantedPos
        //       Iterate:
        //         For each anchor A in this layer:
        //           Traverse from A upwards towards anchor in previous layer (jointToParent):
        //             Pull toward anchor A FABRIK style
        // For each loose root R (looseRoots):
        //   p(R) <- parent of R in C(T) (jointToParent)
        //   DFS from R towards its children and pull FABRIK style (jointToChildren)

        static constexpr int OUTER_ITERS = 1;
        static constexpr int INNER_ITERS = 100;
        for (int i = 0; i < OUTER_ITERS; i++)
        {
            // Forward pass
            mJoints[endEffectorID].pos = targetPos;
            q = std::queue<JointID>();
            q.push(endEffectorID);
            while (!q.empty())
            {
                JointID parentID = q.front();
                q.pop();
                for (auto &[childID, length] : jointToChildren[parentID])
                {
                    assert(childID < inCore.size());
                    if (!inCore[childID]) continue;
                    restoreLink(parentID, childID, length);
                    q.push(childID);
                }
            }

            // Backward pass
            for (auto iter = layerToAnchors.rbegin(); iter != layerToAnchors.rend(); ++iter)
            {
                // Plant planted anchors in this layer
                std::vector<JointID> &anchorIDs = *iter;
                for (JointID anchorID : anchorIDs)
                {
                    assert(anchorID < mJoints.size());
                    assert(inCore[anchorID]);
                    Joint &anchor = mJoints[anchorID];
                    if (anchor.planted)
                    {
                        anchor.pos = anchor.plantedPos;
                    }
                }

                // Restore links up to previous layer
                for (int i = 0; i < INNER_ITERS; i++)
                {
                    for (JointID anchorID : anchorIDs)
                    {
                        JointID currAnchorID = anchorID;
                        do
                        {
                            auto &[parentID, length] = jointToParent[currAnchorID];
                            assert(parentID < mJoints.size());
                            assert(inCore[parentID]);
                            restoreLink(currAnchorID, parentID, length);
                            currAnchorID = parentID;
                        } while (!inLayerBoundary[currAnchorID]);
                    }
                }
            }
        }

        // Restore loose branches
        for (JointID looseRootID : looseRoots)
        {
            // Restore link to parent in core
            assert(looseRootID < mJoints.size());
            assert(!inCore[looseRootID]);
            auto &[parentInCoreID, length] = jointToParent[looseRootID];
            assert(inCore[parentInCoreID]);
            restoreLink(parentInCoreID, looseRootID, length);

            // Forward pass on the rest of the loose branch
            q = std::queue<JointID>();
            q.push(looseRootID);
            while (!q.empty())
            {
                JointID parentID = q.front();
                q.pop();
                for (auto &[childID, length] : jointToChildren[parentID])
                {
                    assert(!inCore[childID]);
                    restoreLink(parentID, childID, length);
                    q.push(childID);
                }
            }
        }

        // Move entire body if end effector is planted
        Joint &endEffector = mJoints[endEffectorID];
        if (endEffector.planted)
        {
            sf::Vector2f d = endEffector.plantedPos - targetPos;
            for (Joint &joint : mJoints)
            {
                joint.pos += d;
            }
        }
    }

    void randUpdate()
    {
        auto rand = [&](int min, int max)
        {
            std::uniform_int_distribution<int> dist(min, max);
            return dist(mRng);
        };

        if (rand(0, 3) == 0)
        {
            JointID randID = rand(0, mJoints.size() - 1);
            if (rand(0, 5) == 0)
            {
                togglePlanted(randID);
            }
            else
            {
                static constexpr float delta = 10.f;
                sf::Vector2f target = mJoints[randID].pos + delta * randUnitVec();
                move(randID, target);
            }
        }
    }

private:
    std::vector<Joint> mJoints;
    std::vector<Link> mLinks;

    sf::Color mCircleColor = sf::Color::Black;
    sf::Color mOutlineColor = sf::Color::White;
    sf::Color mPlantedColor = sf::Color::Red;

    mutable std::mt19937 mRng;

    sf::Vector2f randUnitVec()
    {
        std::uniform_real_distribution<float> u(0.0f, 1.0f);
        float theta = 2.0f * M_PI * u(mRng);
        return {std::cos(theta), std::sin(theta)};
    }
};

class App
{
public:
    App(unsigned int windowWidth, unsigned int windowHeight)
    {
        mWindow = sf::RenderWindow(sf::VideoMode({windowWidth, windowHeight}), "App (SFML)");
        mWindow.setFramerateLimit(60);
    }

    void run()
    {
        while (mWindow.isOpen())
        {
            handleEvents();
            mSlat->randUpdate();
            draw();
        }
    }

    void setSlat(std::unique_ptr<Slat> slat) { mSlat = std::move(slat); }

private:
    sf::RenderWindow mWindow;
    std::unique_ptr<Slat> mSlat;

    int mSelectedJointID = -1;

    struct
    {
        bool leftDown = false;
        bool rightDown = false;
    } mMouse;

    void draw()
    {
        mWindow.clear(sf::Color::Black);
        mSlat->draw(&mWindow);
        mWindow.display();
    }

    void onLeftDown(sf::Vector2f pos) { mSelectedJointID = mSlat->getJointAt(pos); }

    void onLeftUp(sf::Vector2f pos)
    {
        // if (mSelectedJointID != -1)
        // {
        //     mSlat->move(mSelectedJointID, pos);
        // }
    }

    void onRightDown(sf::Vector2f pos)
    {
        int jointToPlant = mSlat->getJointAt(pos);
        if (jointToPlant != -1)
        {
            mSlat->togglePlanted(jointToPlant);
        }
    }

    void onRightUp(sf::Vector2f pos) {}

    void onMouseMove(sf::Vector2f pos)
    {
        if (mMouse.leftDown && mSelectedJointID != -1)
        {
            mSlat->move(mSelectedJointID, pos);
        }
    }

    void onKeyPressed(sf::Keyboard::Scancode key) { using Key = sf::Keyboard::Scancode; }

    /**
     * @brief	Handles SFML events.
     */
    void handleEvents()
    {
        while (const std::optional<sf::Event> event = mWindow.pollEvent())
        {
            if (event->is<sf::Event::Closed>())
            {
                mWindow.close();
            }

            // Mouse down
            else if (const auto *mouseDown = event->getIf<sf::Event::MouseButtonPressed>())
            {
                if (mouseDown->button == sf::Mouse::Button::Left)
                {
                    mMouse.leftDown = true;
                    onLeftDown(sf::Vector2f{mouseDown->position});
                }
                else if (mouseDown->button == sf::Mouse::Button::Right)
                {
                    mMouse.rightDown = true;
                    onRightDown(sf::Vector2f{mouseDown->position});
                }
            }

            // Mouse up
            else if (const auto *mouseDown = event->getIf<sf::Event::MouseButtonReleased>())
            {
                if (mouseDown->button == sf::Mouse::Button::Left)
                {
                    mMouse.leftDown = false;
                    onLeftUp(sf::Vector2f{mouseDown->position});
                }
                else if (mouseDown->button == sf::Mouse::Button::Right)
                {
                    mMouse.rightDown = false;
                    onRightUp(sf::Vector2f{mouseDown->position});
                }
            }

            // Mouse move
            else if (const auto *mouseMoved = event->getIf<sf::Event::MouseMoved>())
            {
                onMouseMove(sf::Vector2f{mouseMoved->position});
            }

            // Key pressed
            else if (const auto *keyPressed = event->getIf<sf::Event::KeyPressed>())
            {
                onKeyPressed(keyPressed->scancode);
            }
        }
    }
};

void createSlat(App &app)
{
    static constexpr float RADIUS = 20.f;
    static constexpr float LENGTH = 100.f;

    std::unique_ptr<Slat> slat = std::make_unique<Slat>(RADIUS, sf::Vector2f{500.f, 300.f});
    JointID root = 0;

    JointID l1 = slat->addJoint(root, RADIUS, LENGTH, sf::degrees(0.f));
    JointID l11 = slat->addJoint(l1, RADIUS, LENGTH, sf::degrees(45.f));
    JointID l111 = slat->addJoint(l11, RADIUS, LENGTH, sf::degrees(0.f));
    JointID l12 = slat->addJoint(l1, RADIUS, LENGTH, sf::degrees(-45.f));
    JointID l121 = slat->addJoint(l12, RADIUS, LENGTH, sf::degrees(0.f));
    JointID l2 = slat->addJoint(root, RADIUS, LENGTH, sf::degrees(60.f));
    JointID l21 = slat->addJoint(l2, RADIUS, LENGTH, sf::degrees(45.f));
    JointID l3 = slat->addJoint(root, RADIUS, LENGTH, sf::degrees(-60.f));
    JointID l31 = slat->addJoint(l3, RADIUS, LENGTH, sf::degrees(-45.f));

    app.setSlat(std::move(slat));
}

int main()
{
    App app(1024, 680);
    createSlat(app);
    app.run();
    return 0;
}
