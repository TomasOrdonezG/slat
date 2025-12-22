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

struct Joint
{
    Joint(float radius) : radius(radius)
    {
        circ.setOrigin({radius, radius});
        circ.setRadius(radius);
    }

    sf::Vector2f pos;
    sf::CircleShape circ;
    const float radius;
    const float mass = 1.f;
    sf::Color fillColor = sf::Color::Black;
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
        mAdj.emplace_back();
        mAnchorID = 0;
    }

    /**
     * @brief	Draw the Slat to an SFML window.
     * @param	window	SFML window to draw to.
     */
    void draw(sf::RenderWindow *window)
    {
        if (mJoints.empty()) return;

        // DFS for drawing
        std::vector<bool> visited(mJoints.size(), false);
        std::function<void(JointID)> drawJointDFS = [&](JointID parentID)
        {
            const Joint &parent = mJoints[parentID];

            // Draw links and children
            for (auto &p : mAdj[parentID])
            {
                JointID childID = p.first;
                if (visited[childID]) continue;
                const Joint &child = mJoints[p.first];

                sf::VertexArray line(sf::PrimitiveType::Lines, 2);
                line[0].position = parent.pos;
                line[1].position = child.pos;
                window->draw(line);

                visited[childID] = true;
                drawJointDFS(childID);
            }

            // Draw parent circle
            Joint &joint = mJoints[parentID];
            joint.circ.setOutlineThickness(2.f);
            joint.circ.setOutlineColor(mOutlineColor);
            joint.circ.setFillColor(parentID == mAnchorID ? mPlantedColor : joint.fillColor);
            joint.circ.setPosition(joint.pos);
            window->draw(joint.circ);
        };
        visited[0] = true;
        drawJointDFS(0);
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
        mAdj.emplace_back();

        // Add to adjacency lists
        mAdj[neighbourID].push_back({newJointID, linkLength});
        mAdj[newJointID].push_back({neighbourID, linkLength});

        // Compute position of endjoint
        Joint &neighbour = mJoints[neighbourID];
        Joint &newJoint = mJoints[newJointID];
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
     * @brief	Set the anchor joint.
     * @param	jointID	    ID of the new anchor joint.
     */
    void setAnchor(JointID jointID)
    {
        assert(jointID < mJoints.size());
        mAnchorID = jointID;
    }

    /**
     * @brief	Restores a link between two joints.
     * @param	anchorID	Joint ID of the anchor (the joint that doesn't move).
     * @param	otherID     Joint ID of the other (the joint that moves).
     * @param	length	    Target length between anchor and target joints.
     */
    void restoreLink(JointID anchorID, JointID otherID, float length)
    {
        assert(anchorID < mJoints.size());
        assert(otherID < mJoints.size());
        const Joint &anchor = mJoints[anchorID];
        Joint &other = mJoints[otherID];

        sf::Vector2f d = other.pos - anchor.pos;
        sf::Vector2f targetPos = anchor.pos + length * d.normalized();

        // other.pos = targetPos;
        const float alpha = other.mass / (anchor.mass + other.mass);
        other.pos = other.pos * alpha + targetPos * (1.f - alpha);
    }

    /**
     * @brief	Move a joint to a target position.
     * @param	endEffectorID	Joint ID of the joint to move.
     * @param	targetPos	    Target position of the end effector.
     */
    void move(JointID endEffectorID, sf::Vector2f targetPos)
    {
        assert(endEffectorID < mJoints.size());
        sf::Vector2f originalAnchorPos = mJoints[mAnchorID].pos;

        // 1. Find chain from end effector to anchor
        std::vector<std::pair<JointID, float>> chainChild(mJoints.size());
        std::vector<std::pair<JointID, float>> parent(mJoints.size());
        std::vector<bool> visited(mJoints.size(), false);
        std::function<bool(JointID)> dfs = [&](JointID currID)
        {
            mJoints[currID].fillColor = sf::Color::Black; // ! DEBUG
            bool inChain = currID == mAnchorID;
            for (const auto &p : mAdj[currID])
            {
                JointID childID = p.first;
                if (visited[childID]) continue;
                visited[childID] = true;

                parent[childID] = {currID, p.second};
                if (dfs(childID))
                {
                    mJoints[currID].fillColor = sf::Color::Green; // ! DEBUG
                    inChain = true;
                    chainChild[currID] = p;
                }
            }
            return inChain;
        };
        chainChild[mAnchorID] = {mAnchorID, 0.f};
        parent[endEffectorID] = {endEffectorID, 0.f};
        visited[endEffectorID] = true;
        dfs(endEffectorID);

        // 2. FABRIK
        sf::Vector2f originaEndPos = mJoints[endEffectorID].pos;
        static constexpr int ITERS = 1;
        for (int i = 0; i < ITERS; i++)
        {
            if (endEffectorID == mAnchorID)
            {
                mJoints[endEffectorID].pos = originalAnchorPos;
            }
            else
            {
                mJoints[endEffectorID].pos = targetPos;
            }

            // Forward pass
            JointID currChainID = endEffectorID;
            while (currChainID != mAnchorID)
            {
                JointID nextChainID = chainChild[currChainID].first;
                float lengthToNext = chainChild[currChainID].second;
                restoreLink(currChainID, nextChainID, lengthToNext);
                currChainID = nextChainID;
            }

            // Backward pass
            mJoints[mAnchorID].pos = originalAnchorPos;
            currChainID = mAnchorID;
            while (currChainID != endEffectorID)
            {
                JointID nextChainID = parent[currChainID].first;
                float lengthToNext = parent[currChainID].second;
                restoreLink(currChainID, nextChainID, lengthToNext);
                currChainID = nextChainID;
            }
        }

        // 3. Push body if end effector is anchored
        if (endEffectorID == mAnchorID)
        {
            sf::Vector2f solvedEndPos = mJoints[endEffectorID].pos;
            sf::Vector2f attemptDelta = solvedEndPos - targetPos;
            if (attemptDelta.lengthSquared() > 1e-8f)
            {
                for (JointID jointID = 0; jointID < mJoints.size(); jointID++)
                {
                    if (jointID == mAnchorID) continue;
                    mJoints[jointID].pos += attemptDelta;
                }
            }
        }

        // 4. Reattach lose branches
        JointID currChainID = endEffectorID;
        while (true)
        {
            JointID nextChainID = chainChild[currChainID].first;
            JointID prevChainID = parent[currChainID].first;

            // FABRIK forward pass on each child of current chain joint that is not in the chain
            for (const auto &p : mAdj[currChainID])
            {
                // Skip child if it's in the chain
                JointID looseRootID = p.first;
                if (looseRootID == nextChainID || looseRootID == prevChainID)
                {
                    continue;
                }

                mJoints[looseRootID].fillColor = sf::Color::Magenta; // ! DEBUG
                restoreLink(currChainID, looseRootID, p.second);

                visited = std::vector<bool>(mJoints.size(), false);
                std::queue<JointID> q;
                visited[currChainID] = true;
                visited[looseRootID] = true;
                q.push(looseRootID);
                while (!q.empty())
                {
                    JointID currID = q.front();
                    q.pop();
                    for (const auto &p : mAdj[currID])
                    {
                        JointID childID = p.first;
                        if (visited[childID]) continue;

                        restoreLink(currID, childID, p.second);

                        visited[childID] = true;
                        q.push(childID);
                    }
                }
            }

            if (currChainID == mAnchorID) break;
            currChainID = nextChainID;
        }

        mJoints[endEffectorID].fillColor = sf::Color::Blue;
    }

    /**
     * @brief	Restore all link lengths from the anchor.
     */
    void update()
    {
        std::vector<bool> visited(mJoints.size(), false);
        std::queue<JointID> q;
        visited[mAnchorID] = true;
        q.push(mAnchorID);
        while (!q.empty())
        {
            JointID currID = q.front();
            q.pop();
            for (const auto &p : mAdj[currID])
            {
                JointID childID = p.first;
                if (visited[childID]) continue;
                restoreLink(currID, childID, p.second);
                visited[childID] = true;
                q.push(childID);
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
                setAnchor(randID);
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
    std::vector<std::vector<std::pair<JointID, float>>> mAdj;

    JointID mAnchorID;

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

            if (mSelectedJointID != -1)
            {
                mSlat->move(mSelectedJointID, sf::Vector2f{sf::Mouse::getPosition()});
            }
            else
            {
                mSlat->update();
            }

            // mSlat->randUpdate();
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

    void onLeftUp(sf::Vector2f pos) { mSelectedJointID = -1; }

    void onRightDown(sf::Vector2f pos)
    {
        int jointToPlant = mSlat->getJointAt(pos);
        if (jointToPlant != -1)
        {
            mSlat->setAnchor(jointToPlant);
        }
    }

    void onRightUp(sf::Vector2f pos) {}

    void onMouseMove(sf::Vector2f pos) {}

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
