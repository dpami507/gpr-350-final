#include <iostream>

#include <raylib.h>
#include <raymath.h> //Needed for most Raylib math functions
#include <cyclone/cyclone.h>
#include <imgui.h>
#include <rlImGui.h>
#include "rlgl.h"

#include <ew/camera.h>
#include <ew/conversions.h>

#include <engine/helpers.h>
#include <engine/Debug.h>
#include "engine/TimerRegistry.h"

#include "engine/PlanetManager.h"
#include "engine/RandomGen.h"

#include <random>
#include <chrono>

using namespace engine;

struct AppSettings {
    cyclone::real cor = 0.65;
    cyclone::real friction = 0.8f;

    bool useOctree = true;
    bool optimize = true;

    bool debugOn = false;
    float debugTimestep = 0.016f;
    int collisionIterations = 40;

    cyclone::real mPlanetoidLinDamping = 1.0f;
    cyclone::real mPlanetoidAngDamping = 1.0f;
}_appSettings;

const int BALL_COUNT = 8192; //1024, 2048, 4096, 8192, 16384, 32768;
const int ROOM_SIZE = 10;
const int MAX_COLLISIONS = 500000;
<<<<<<< Updated upstream
const int CELL_SIZE = 2;
=======
const int CELL_SIZE = 4;

const int DEMO_ID = 2; // to switch demos fast for the presentation
>>>>>>> Stashed changes

const float G = 2.67 * pow(10, -32);
void createSolarSystem(PlanetManager& planetManager);
void createStressTest(PlanetManager& planetManager);
void asteroidAngularTest(PlanetManager& planetManager);

void initCamera(Camera& camera)
{
    camera.position = { 0.0f, 3.0f, 9.0f };   // Camera position
    camera.target = { -1.0f, 0.0f, 0.0f };       // Camera looking at point
    camera.up = { 0.0f, 1.0f, 0.0f };           // Camera up vecto
    camera.fovy = 50.0f;                        // Camera vertical field-of-view in degrees
    camera.projection = CAMERA_PERSPECTIVE;     // Camera projection type - perspective vs orthographic
}
void handleInput(Camera& camera, cyclone::real dt)
{
    //Input
    if (IsMouseButtonPressed(MOUSE_RIGHT_BUTTON)) {
        DisableCursor();
    }
    if (IsMouseButtonReleased(MOUSE_RIGHT_BUTTON)) {
        EnableCursor();
    }
    //Only allow movement if the cursor is hidden
    if (IsCursorHidden()) {
        ew::UpdateFlyCamera(&camera, dt, 20);
    }
}

int main() {
    // Initialization \
    --------------------------------------------------------------------------------------

    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE);
    InitWindow(1280, 720, "octing some trees");

    PlanetManager planetManager;
    planetManager.init(BALL_COUNT);

    planetManager.loadTexture("vision", "assets/vision.png");

    // texutres: https://www.solarsystemscope.com/textures/
    planetManager.loadTexture("mercury", "assets/body-textures/mercury.jpg");
    planetManager.loadTexture("venus", "assets/body-textures/venus.jpg");
    planetManager.loadTexture("earth", "assets/body-textures/earth.jpg");
    planetManager.loadTexture("mars", "assets/body-textures/mars.jpg");
    planetManager.loadTexture("jupiter", "assets/body-textures/jupiter.jpg");
    planetManager.loadTexture("saturn", "assets/body-textures/saturn.jpg");
    planetManager.loadTexture("uranus", "assets/body-textures/uranus.jpg");
    planetManager.loadTexture("neptune", "assets/body-textures/neptune.jpg");
    planetManager.loadTexture("sun", "assets/body-textures/sun.jpg");
    planetManager.loadTexture("moon", "assets/body-textures/moon.jpg");

    planetManager.loadGravityCompute("assets/gravityCompute.glsl");

    // Optimization
    cyclone::SpacialHashing hashing(CELL_SIZE);

    // create systems
    //createSolarSystem(planetManager);
    //createStressTest(planetManager);
    asteroidAngularTest(planetManager);

    rlImGuiSetup(true);

    Camera3D camera = { 0 };
    initCamera(camera);

    cyclone::ContactResolver* resolver = new cyclone::ContactResolver(_appSettings.collisionIterations, 0.01f, 0.01f);
    cyclone::CollisionData* data = new cyclone::CollisionData();
    data->setCoeffRestitution(_appSettings.cor); // this could cause problems but probably works fine
    data->setFriction(_appSettings.friction);
    data->init(MAX_COLLISIONS);

    planetManager.initGravityBuffers();

    Debug::success() << "Application Started";

    TimerRegistry timerRegistry;
    timerRegistry.createTimer("Total Frame");

    timerRegistry.createTimer("Update Planets");

    timerRegistry.createTimer("Update Gravity SSBO");
    timerRegistry.createTimer("Read Compute");
    timerRegistry.createTimer("Dispatch");

    timerRegistry.createTimer("Insertion");
    timerRegistry.createTimer("Collision Query");
    timerRegistry.createTimer("Collision Check");
    timerRegistry.createTimer("Collision Resolve");

    timerRegistry.createTimer("Draw Call");

    while (!WindowShouldClose()) {

        timerRegistry.startTimer("Total Frame");

        //Seconds between previous frame and this one
        float deltaTime = GetFrameTime();
        handleInput(camera, deltaTime);

        // if debug is on, we only update a frame when a button is pressed.
        if (!_appSettings.debugOn) {

            data->setToStart();

            timerRegistry.startTimer("Update Planets");
            // update rigidbody & internals
            planetManager.integrateRigidbodies(deltaTime, 1.0f);
            planetManager.updateColliders();
            timerRegistry.stopTimer("Update Planets");
            int index = 0;

            for (const auto& collider : planetManager.getColliders())
            {
                cyclone::Vector3 position = collider.getRigidbody()->getAngularVelocity();

                std::cout
                    << "Sphere " << index++
                    << " Position: "
                    << position.x << ", "
                    << position.y << ", "
                    << position.z << '\n';
            }

            // update computeSSBO
            timerRegistry.startTimer("Update Gravity SSBO");
            //planetManager.updateGravitySSBO();
            timerRegistry.stopTimer("Update Gravity SSBO");

            // disptach
            timerRegistry.startTimer("Dispatch");
            //planetManager.dispatchGravityCompute();
            timerRegistry.stopTimer("Dispatch");

            // do planetary gravity
            timerRegistry.startTimer("Read Compute");
            //planetManager.readComputeResults();
            timerRegistry.stopTimer("Read Compute");

            // clear map and insert
            timerRegistry.startTimer("Insertion");
            hashing.clear();
            for (cyclone::Collider& c : planetManager.getColliders())
                hashing.insert(&c);
            timerRegistry.stopTimer("Insertion");

            // query collisions
            timerRegistry.startTimer("Collision Query");
            std::vector<std::pair<cyclone::Collider*, cyclone::Collider*>> pairs;
            hashing.queryPossiblePairs(pairs);
            timerRegistry.stopTimer("Collision Query");

            timerRegistry.startTimer("Collision Check");
            for (auto& p : pairs)
            {
                // check for overlap
                bool hit = cyclone::CollisionTests::checkCollide(p.first, p.second, data);
                if (hit)
                {
                    p.first->incrementOverlapCount();
                    p.second->incrementOverlapCount();
                }
            }
            timerRegistry.stopTimer("Collision Check");

            // resolve
            timerRegistry.startTimer("Collision Resolve");
             resolver->resolveContacts(data->getArray(), data->getCount(), deltaTime);
            timerRegistry.stopTimer("Collision Resolve");
        }
        //Drawing
        BeginDrawing();

        timerRegistry.startTimer("Draw Call");
        //3D mode draws objects in right handed vector space
        BeginMode3D(camera);
        ClearBackground(BLACK);

        planetManager.draw();
        timerRegistry.stopTimer("Draw Call");

        EndMode3D();

        timerRegistry.stopTimer("Total Frame");

        //Outside of 3D mode, we can draw 2D things directly to the screen in pixel coordinates
        DrawFPS(GetScreenWidth() - 128, 16);

        //ImGUI
        rlImGuiBegin();
        ImGui::Begin("SETTINGS");

        std::string ballText = "Balls: " + std::to_string(planetManager.getRegisteredPlanetCount());
        ImGui::Text(ballText.c_str());

        ImGui::End();
        ImGui::Begin("Timers");
        timerRegistry.ImGUI();
        ImGui::End();
        rlImGuiEnd();

        EndDrawing();
    }

    data->cleanup();

    CloseWindow();

    Debug::warn() << "Application Closing";

    Debug::removeInstance();
}

void createSolarSystem(PlanetManager& planetManager)
{
    // data from: 
    // https://physics.bu.edu/~duffy/EssentialPhysics/chapter08/solar_system_data.pdf
    // https://science.nasa.gov/resource/solar-system-sizes/
    // 

    // sun
    planetManager.registerPlanet(cyclone::Vector3(0.00, 0, 0), cyclone::Vector3(0, 0, 0), 2e19, 0.5, "sun");
    // mercury
    planetManager.registerPlanet(cyclone::Vector3(0.58, 0, 0), cyclone::Vector3(0, 0, PlanetManager::getOrbitalSpeed(G, 2e19, 0.58)), 3.30e12, 0.15, "mercury");
    // venus
    planetManager.registerPlanet(cyclone::Vector3(1.08, 0, 0), cyclone::Vector3(0, 0, PlanetManager::getOrbitalSpeed(G, 2e19, 1.08)), 4.87e13, 0.25, "venus");
    // earth
    planetManager.registerPlanet(cyclone::Vector3(1.50, 0, 0), cyclone::Vector3(0, 0, PlanetManager::getOrbitalSpeed(G, 2e19, 1.50)), 5.97e13, 0.25, "earth");
    // mars
    planetManager.registerPlanet(cyclone::Vector3(2.28, 0, 0), cyclone::Vector3(0, 0, PlanetManager::getOrbitalSpeed(G, 2e19, 2.28)), 6.40e12, 0.2, "mars");
    // jupiter
    planetManager.registerPlanet(cyclone::Vector3(7.79, 0, 0), cyclone::Vector3(0, 0, PlanetManager::getOrbitalSpeed(G, 2e19, 7.79)), 1.90e16, 0.75, "jupiter");
    // saturn
    planetManager.registerPlanet(cyclone::Vector3(14.3, 0, 0), cyclone::Vector3(0, 0, PlanetManager::getOrbitalSpeed(G, 2e19, 14.3)), 5.68e15, 0.5, "saturn");
    // uranus
    planetManager.registerPlanet(cyclone::Vector3(28.8, 0, 0), cyclone::Vector3(0, 0, PlanetManager::getOrbitalSpeed(G, 2e19, 28.8)), 8.68e14, 0.5, "uranus");
    // netpune
    planetManager.registerPlanet(cyclone::Vector3(45.0, 0, 0), cyclone::Vector3(0, 0, PlanetManager::getOrbitalSpeed(G, 2e19, 45.0)), 1.02e15, 0.5, "neptune");
    // asteriods
    for (int i = 0; i < 100; i++)
    {
        float dist = RandomGenerator::getRandomFloat(3.29, 4.79);
        float height = RandomGenerator::getRandomFloat(-1, 1);
        float angle = RandomGenerator::getRandomFloat(0, 6.28);

        cyclone::Vector3 pos(cos(angle) * dist, height, sin(angle) * dist);
        cyclone::Vector3 vel = (-pos.unit() % cyclone::Vector3::UP).unit() * PlanetManager::getOrbitalSpeed(G, 2e19, pos.magnitude());
        cyclone::real mass = RandomGenerator::getRandomFloat(1.0e12, 1.5e12);

        planetManager.registerPlanet(pos, vel, mass, 0.1, "moon");
    }
}
void createStressTest(PlanetManager& planetManager)
{
    // sun
    planetManager.registerPlanet(cyclone::Vector3(0, 0, 0), cyclone::Vector3(0, 0, 0), 2e19, 0.5, "sun");
    // asteriods
    for (int i = 0; i < 4096; i++)
    {
        float dist = RandomGenerator::getRandomFloat(3.29, 4.79);
        float height = RandomGenerator::getRandomFloat(-1, 1);
        float angle = RandomGenerator::getRandomFloat(0, 6.28);

        cyclone::Vector3 pos(cos(angle) * dist, height, sin(angle) * dist);
        cyclone::Vector3 vel = (-pos.unit() % cyclone::Vector3::UP).unit() * PlanetManager::getOrbitalSpeed(G, 2e19, pos.magnitude());
        cyclone::real mass = RandomGenerator::getRandomFloat(1.0e12, 1.5e12);

        planetManager.registerPlanet(pos, vel, mass, 0.1, "moon");
    }
}

// creates 2 asteroids to be dragged towards each other and roll off of each other in the resulting collision
void asteroidAngularTest(PlanetManager& planetManager) {
    // variables to mess with fot the collisions
    cyclone::real sphereRadius = 0.5f;
    cyclone::real mass = 1.0f;
    cyclone::real speedOfCollision = 6.f;
    cyclone::real startingX = -6.f;

    // first asteriod moving towards the other
    planetManager.registerPlanet(
        cyclone::Vector3(startingX, 0.0f, 0.f),
        cyclone::Vector3(speedOfCollision, 0.0f, 0.0f),
        mass,
        sphereRadius,
        "moon"
    );

    // give it an initial spin for better results
    planetManager.getColliders().back().getRigidbody()->setAngularVelocity(cyclone::Vector3(0.f, 0, speedOfCollision * 3.f));

    // second asteriod 
    planetManager.registerPlanet(
        cyclone::Vector3(0.0f, 0.0f, 0.0f),
        cyclone::Vector3(0.0f, 0.0f, 0.0f),
        mass, // keep the mass the same to make sure they both spin an equal amount
        sphereRadius,
        "earth"
    );

    // first asteriod moving towards the other
    planetManager.registerPlanet(
        cyclone::Vector3(-startingX, 0.0f, 0.f),
        cyclone::Vector3(-speedOfCollision, 0.0f, 0.0f),
        mass,
        sphereRadius,
        "sun"
    );

    // give it an initial spin for better results
    planetManager.getColliders().back().getRigidbody()->setAngularVelocity(cyclone::Vector3(0.f, 0, -speedOfCollision * 3.f));
    // first asteriod moving towards the other
    planetManager.registerPlanet(
        cyclone::Vector3(0.0f, -startingX, 0.f),
        cyclone::Vector3(0.f, -speedOfCollision, 0.0f),
        mass ,
        sphereRadius,
        "saturn"
    );

    // give it an initial spin for better results
    planetManager.getColliders().back().getRigidbody()->setAngularVelocity(cyclone::Vector3(speedOfCollision * 3.f, 0, 0));
}

