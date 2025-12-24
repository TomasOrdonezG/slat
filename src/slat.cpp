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
#include <memory>
#include <random>
#include <vector>

using JointID = size_t;
using LinkID = size_t;

/**
 * @brief	A Self-Locomoted Articulated Tree (SLAT).
 */
class Slat
{
public:
    /**
     * @brief	Construct a new Slat object.
     * @param	radius	    Radius of the first joint.
     * @param	mass 	    Mass of the first joint.
     * @param	position	Position of the first joint.
     * @note    Root joint's ID is 0.
     */
    Slat(float radius, float mass, sf::Vector2f position) : mRng(time(nullptr))
    {
        mJoints.emplace_back(radius, mass);
        mJoints[0].pos = position;
        mAnchorID = 0;
        mAnchorPos = position;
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
        for (JointID i = 0; i < mJoints.size(); i++)
        {
            Joint &joint = mJoints[i];
            joint.circ.setOutlineThickness(2.f);
            joint.circ.setOutlineColor(mOutlineColor);
            joint.circ.setFillColor(i == mAnchorID ? mAnchorColor : joint.fillColor);
            joint.circ.setPosition(joint.pos);
            window->draw(joint.circ);
        }
    }

    /**
     * @brief	Link two joints.
     * @param	neighbourID	Joint ID if the joint to attach to.
     * @param	endRadius   Radius of new joint.
     * @param	endMass     Mass of new joint.
     * @param	linkLength	Length of the link.
     * @param	linkAngle	Angle of the link from the neighbour.
     * @return	JointID	ID of the new joint.
     */
    JointID addJoint(JointID neighbourID, float endRadius, float endMass, float linkLength,
                     sf::Angle linkAngle)
    {
        assert(neighbourID < mJoints.size());

        // Create new joint
        JointID newJointID = mJoints.size();
        mJoints.emplace_back(endRadius, endMass);

        // Create link
        LinkID linkID = mLinks.size();
        mLinks.emplace_back(neighbourID, newJointID, linkLength);

        // Compute position of endjoint
        Joint &neighbour = mJoints[neighbourID];
        Joint &newJoint = mJoints[newJointID];
        newJoint.pos = neighbour.pos + linkLength * sf::Vector2f(cos(linkAngle.asRadians()),
                                                                 sin(linkAngle.asRadians()));

        return newJointID;
    }

    /**
     * @brief	Selects a joint.
     * @param	targetPos	Target position to select at.
     */
    void selectJoint(sf::Vector2f targetPos)
    {
        for (JointID i = 0; i < mJoints.size(); i++)
        {
            const sf::Vector2f pos = mJoints[i].pos;
            const float r = mJoints[i].radius;
            if ((pos - targetPos).lengthSquared() < r * r)
            {
                mSelectedJoint = &mJoints[i];
                return;
            }
        }
    }

    /**
     * @brief	Deselects the selected joint.
     */
    void deselectJoint() { mSelectedJoint = NULL; }

    void setMousePos(sf::Vector2f mousePos) { mMousePos = mousePos; }

    /**
     * @brief	Toggle anchored state of a joint given a position.
     * @param	targetPos	Target position to select at.
     */
    void setAnchor(sf::Vector2f targetPos)
    {
        for (JointID i = 0; i < mJoints.size(); i++)
        {
            const sf::Vector2f pos = mJoints[i].pos;
            const float r = mJoints[i].radius;
            if ((pos - targetPos).lengthSquared() < r * r)
            {
                mAnchorID = i;
                mAnchorPos = mJoints[i].pos;
                return;
            }
        }
    }

    /**
     * @brief	Update the state of the SLAT by one time step.
     * @param   dt  Delta time since of current time step.
     */
    void update(float dt)
    {
        // Apply force to selected joint
        if (mSelectedJoint != NULL)
        {
            const sf::Vector2f force = mMousePos - mSelectedJoint->pos;
            mSelectedJoint->force += force;
        }

        // Spring forces
        for (const Link &link : mLinks)
        {
            // Elastic forces
            Joint &a = mJoints[link.a];
            Joint &b = mJoints[link.b];
            sf::Vector2f d = b.pos - a.pos;
            const float l = d.length();
            if (l <= 1e-8f) continue;
            d /= l;
            sf::Vector2f forceSpring = link.stiffness * (l - link.restLength) * d;

            // Damping
            const float vrel = (b.vel - a.vel).dot(d);
            const sf::Vector2f forceDamp = DAMP_BETA * link.stiffness * vrel * d;

            // Update
            a.force += forceSpring + forceDamp;
            b.force -= forceSpring + forceDamp;
        }

        // Apply elastic force from links to their endpoints
        const float linearDamping = 0.9f;
        const float dampFactor = std::max(0.f, 1.f - linearDamping * dt);
        for (Joint &joint : mJoints)
        {
            const sf::Vector2f acc = joint.force / joint.mass;
            joint.vel += acc * dt;
            joint.vel *= dampFactor;
            joint.pos += joint.vel * dt;
            joint.force = {0.f, 0.f};
        }

        // Update body relative to anchor
        sf::Vector2f delta = mJoints[mAnchorID].pos - mAnchorPos;
        for (Joint &joint : mJoints)
        {
            joint.pos -= delta;
        }
    }

private:
    static constexpr float DAMP_BETA = 0.01f;

    struct Joint
    {
        Joint(float radius, float mass) : radius(radius), mass(mass)
        {
            circ.setOrigin({radius, radius});
            circ.setRadius(radius);
        }

        sf::Vector2f pos;
        sf::Vector2f vel{0.f, 0.f};
        sf::Vector2f force{0.f, 0.f};
        const float mass;

        sf::CircleShape circ;
        const float radius;
        sf::Color fillColor = sf::Color::Black;
    };

    struct Link
    {
        Link(JointID idA, JointID idB, float length) : a(idA), b(idB), restLength(length) {}

        JointID a;
        JointID b;
        float stiffness = 1000.f;
        float restLength;
    };

    std::vector<Joint> mJoints;
    std::vector<Link> mLinks;

    Joint *mSelectedJoint = NULL;
    sf::Vector2f mMousePos = {0.f, 0.f};

    JointID mAnchorID;
    sf::Vector2f mAnchorPos;

    sf::Color mOutlineColor = sf::Color::White;
    sf::Color mAnchorColor = sf::Color::Red;
    mutable std::mt19937 mRng;
};

class App
{
public:
    App(unsigned int windowWidth, unsigned int windowHeight)
    {
        mWindow = sf::RenderWindow(sf::VideoMode({windowWidth, windowHeight}), "SLAT (SFML)");
        mWindow.setFramerateLimit(60);
    }

    void run()
    {
        sf::Clock clock;
        float dt;
        while (mWindow.isOpen())
        {
            handleEvents();
            dt = clock.restart().asSeconds();
            mSlat->setMousePos(sf::Vector2f{sf::Mouse::getPosition()});
            mSlat->update(dt);
            draw();
        }
    }

    void setSlat(std::unique_ptr<Slat> slat) { mSlat = std::move(slat); }

private:
    sf::RenderWindow mWindow;
    std::unique_ptr<Slat> mSlat;

    void draw()
    {
        mWindow.clear(sf::Color::Black);
        mSlat->draw(&mWindow);
        mWindow.display();
    }

    void onLeftDown(sf::Vector2f pos) { mSlat->selectJoint(pos); }

    void onLeftUp(sf::Vector2f pos) { mSlat->deselectJoint(); }

    void onRightDown(sf::Vector2f pos) { mSlat->setAnchor(pos); }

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
                    onLeftDown(sf::Vector2f{mouseDown->position});
                }
                else if (mouseDown->button == sf::Mouse::Button::Right)
                {
                    onRightDown(sf::Vector2f{mouseDown->position});
                }
            }

            // Mouse up
            else if (const auto *mouseDown = event->getIf<sf::Event::MouseButtonReleased>())
            {
                if (mouseDown->button == sf::Mouse::Button::Left)
                {
                    onLeftUp(sf::Vector2f{mouseDown->position});
                }
                else if (mouseDown->button == sf::Mouse::Button::Right)
                {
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
    static constexpr float MASS = 1.f;
    static constexpr float LENGTH = 100.f;

    std::unique_ptr<Slat> slat = std::make_unique<Slat>(RADIUS, MASS, sf::Vector2f{500.f, 300.f});
    JointID root = 0;

    JointID l1 = slat->addJoint(root, RADIUS, MASS, LENGTH, sf::degrees(0.f));
    JointID l11 = slat->addJoint(l1, RADIUS, MASS, LENGTH, sf::degrees(45.f));
    JointID l111 = slat->addJoint(l11, RADIUS, MASS, LENGTH, sf::degrees(0.f));
    JointID l12 = slat->addJoint(l1, RADIUS, MASS, LENGTH, sf::degrees(-45.f));
    JointID l121 = slat->addJoint(l12, RADIUS, MASS, LENGTH, sf::degrees(0.f));
    JointID l2 = slat->addJoint(root, RADIUS, MASS, LENGTH, sf::degrees(60.f));
    JointID l21 = slat->addJoint(l2, RADIUS, MASS, LENGTH, sf::degrees(45.f));
    JointID l3 = slat->addJoint(root, RADIUS, MASS, LENGTH, sf::degrees(-60.f));
    JointID l31 = slat->addJoint(l3, RADIUS, MASS, LENGTH, sf::degrees(-45.f));

    app.setSlat(std::move(slat));
}

int main()
{
    App app(1024, 680);
    createSlat(app);
    app.run();
    return 0;
}
