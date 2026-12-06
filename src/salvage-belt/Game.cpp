/**
 * @file
 * @brief Native event loop, camera controls, and in-game interface.
 */
#include "salvage-belt/Game.hpp"
#include "salvage-belt/Presentation.hpp"

#include <raymath.h>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <exception>
#include <format>
#include <iostream>
#include <numbers>
#include <string>
#include <string_view>
#include <utility>

namespace salvage::visual {
namespace {
using namespace core;
using namespace palette;

constexpr float topHeight = 62;
constexpr float footerHeight = 54;
constexpr float margin = 24;
constexpr float explorerPanelWidth = 348;
constexpr float metricsWidth = 306;
constexpr float metricsHeight = 380;
constexpr Vector3 up{0, 1, 0};
constexpr float radiansToDegrees = 180.0f / std::numbers::pi_v<float>;
constexpr std::array algorithms{Algorithm::bruteForce, Algorithm::kdTree, Algorithm::sweepAndPrune};
constexpr std::array<const char*, 3> algorithmLabels{"Brute force", "K-d tree", "Sweep and prune"};
constexpr std::array<const char*, 3> densityLabels{"Sparse", "Standard", "Dense"};
constexpr std::array<std::size_t, 10> bodyCounts{64, 128, 256, 512, 1024, 2048, 4096, 8192, 16384, 32768};
constexpr std::array<double, 4> driftSpeeds{0, 2, 5, 10};

enum class Action { menu, rescue, explore, pause, tick, reset, camera, apply, mute, quit };

void label(const std::string& value, float x, float y, int size, Color color = palette::text) {
    DrawText(value.c_str(), static_cast<int>(x), static_cast<int>(y), size, color);
}

void rightLabel(const std::string& value, float right, float y, int size, Color color = palette::text) {
    label(value, right - static_cast<float>(MeasureText(value.c_str(), size)), y, size, color);
}

void box(Rectangle bounds, Color color) { DrawRectangleRec(bounds, color); }

void card(Rectangle bounds, Color fill = palette::panel) {
    box(bounds, fill);
    DrawRectangleLinesEx(bounds, 1, line);
}

bool hovered(Rectangle bounds) { return CheckCollisionPointRec(GetMousePosition(), bounds); }

bool button(Rectangle bounds, const char* caption, bool selected = false, bool enabled = true) {
    const bool hot = enabled && hovered(bounds);
    Color fill{16, 34, 49, 255};
    if (selected) fill = {30, 66, 73, 255};
    if (hot) fill = selected ? Color{39, 87, 92, 255} : Color{28, 51, 66, 255};
    box(bounds, fill);
    DrawRectangleLinesEx(bounds, 1, selected ? cyan : line);
    const int size = 15;
    const auto width = static_cast<float>(MeasureText(caption, size));
    label(caption, bounds.x + (bounds.width - width) / 2, bounds.y + (bounds.height - size) / 2, size,
          enabled ? (selected ? cyan : palette::text) : muted);
    return hot && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

void check(Rectangle bounds, const char* caption, bool& value, Color accent) {
    const bool hot = hovered(bounds);
    if (hot) box(bounds, {20, 42, 56, 255});
    const Rectangle square{bounds.x + 3, bounds.y + 6, 13, 13};
    DrawRectangleLinesEx(square, 1, value ? accent : muted);
    if (value) box({square.x + 3, square.y + 3, 7, 7}, accent);
    label(caption, bounds.x + 24, bounds.y + 6, 14, value ? palette::text : muted);
    if (hot && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) value = !value;
}

float axis(int positive, int negative) {
    return static_cast<float>(IsKeyDown(positive)) - static_cast<float>(IsKeyDown(negative));
}

Vector3 direction(float yaw, float pitch) {
    return {std::sin(yaw) * std::cos(pitch), std::sin(pitch), -std::cos(yaw) * std::cos(pitch)};
}

const char* algorithmLabel(Algorithm algorithm) {
    const auto index = std::ranges::find(algorithms, algorithm) - algorithms.begin();
    return algorithmLabels.at(static_cast<std::size_t>(index));
}

std::string_view indexLabel(Algorithm algorithm) {
    switch (algorithm) {
    case Algorithm::bruteForce: return "All-pairs scan";
    case Algorithm::kdTree: return "K-d tree inspector";
    case Algorithm::sweepAndPrune: return "X-axis intervals";
    }
    return {};
}

struct FreeCamera {
    Vector3 position{};
    float yaw{}, pitch{}, speed{20};

    void place(Vector3 eye, Vector3 aim, float moveSpeed) {
        position = eye;
        const auto view = Vector3Normalize(Vector3Subtract(aim, eye));
        yaw = std::atan2(view.x, -view.z);
        pitch = std::asin(std::clamp(view.y, -1.0f, 1.0f));
        speed = moveSpeed;
    }

    void update(float dt, Vector2 mouse, bool allowKeyboard) {
        yaw = std::remainder(yaw + mouse.x * 0.0033f +
            (allowKeyboard ? axis(KEY_RIGHT, KEY_LEFT) * 1.65f * dt : 0.0f), 2.0f * std::numbers::pi_v<float>);
        pitch = std::clamp(pitch - mouse.y * 0.0033f +
            (allowKeyboard ? axis(KEY_UP, KEY_DOWN) * 1.4f * dt : 0.0f), -1.5f, 1.5f);
        if (!allowKeyboard) return;
        const Vector3 right{std::cos(yaw), 0, std::sin(yaw)};
        const auto forward = direction(yaw, pitch);
        auto move = Vector3Add(Vector3Scale(forward, axis(KEY_W, KEY_S)), Vector3Scale(right, axis(KEY_D, KEY_A)));
        move.y += axis(KEY_E, KEY_Q);
        if (Vector3LengthSqr(move) > 1) move = Vector3Normalize(move);
        const auto fast = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT) ? 2.6f : 1.0f;
        position = Vector3Add(position, Vector3Scale(move, speed * fast * dt));
    }

    Camera3D view() const { return {position, Vector3Add(position, direction(yaw, pitch)), up, 52, CAMERA_PERSPECTIVE}; }
};

class Game {
public:
    Game(const std::string& root, Screen initial) : renderer_(root), audio_(root) {
        if (initial == Screen::sandbox) openExplorer();
        else if (initial == Screen::rescue) openRescue();
        else openMenu();
    }

    bool ready() const { return renderer_.ready(); }
    bool running() const { return running_; }

    void frame() {
        const float dt = std::clamp(GetFrameTime(), 0.0f, 0.1f);
        keys();
        const bool inScene = screen_ != Screen::menu;
        const Vector2 mouse = cameraMouse(inScene && (freeView_ || screen_ == Screen::rescue));
        if (inScene && freeView_) freeCamera_.update(dt, mouse, !seedFocused_);

        FlightInput input{};
        if (screen_ == Screen::rescue && !freeView_) {
            input = {axis(KEY_W, KEY_S), axis(KEY_D, KEY_A), axis(KEY_E, KEY_Q),
                     axis(KEY_RIGHT, KEY_LEFT) * 1.6, axis(KEY_UP, KEY_DOWN) * 1.45, IsKeyDown(KEY_SPACE)};
            if (dt > 0) {
                input.yawRate += mouse.x * 0.0030 / dt;
                input.pitchRate -= mouse.y * 0.0030 / dt;
            }
        }

        if (inScene) advance(dt, input);
        singleStep_ = false;

        const auto events = session_.mission() ? session_.mission()->takeEvents() : RescueEvents{};
        if (events.impact) impactTime_ = 1.0f;
        if (events.latch) notify("Docking latch engaged. Holding position.");
        if (events.abort) notify("Docking hold lost. Realign and try again.");
        if (events.complete) notify("Evacuation pod secured. Flight controls restored.");
        if (impactTime_ > 0) impactTime_ -= dt;
        if (noticeTime_ > 0) noticeTime_ -= dt;

        const auto stage = session_.mission() ? session_.mission()->stage() : RescueStage::approach;
        cinema_ = std::lerp(cinema_, stage == RescueStage::extraction ? 1.0f : 0.0f, 1 - std::exp(-2.8f * dt));
        const auto throttle = static_cast<float>(std::min(std::hypot(input.forward, input.strafe, input.vertical), 1.0));
        const bool nearWreck = screen_ == Screen::rescue && dockTelemetry().range < 50;
        audio_.update(screen_, session_.paused(), muted_, nearWreck, stage, throttle, dt, events);

        const auto& simulation = session_.simulation();
        const bool inspecting = screen_ == Screen::sandbox && overlays_.index &&
                                explorerAlgorithm_ == Algorithm::kdTree;
        if (inspecting) prepareTree(simulation);
        const auto* node = inspecting ? inspectedNode() : nullptr;
        const auto camera = view();
        BeginDrawing();
        ClearBackground(ink);
        if (!node) renderer_.background(camera);
        BeginMode3D(camera);
        if (!node) renderer_.distantObjects(camera);
        const auto world = simulation.world();
        renderer_.field(camera, world, session_.mission() ? RescueMission::firstFieldBody : 0,
                        screen_ == Screen::menu ? GetTime() * 0.7 : session_.simulatedSeconds(), screen_ == Screen::menu,
                        node ? std::span<const TreeBody>{treeRoles_} : std::span<const TreeBody>{});
        if (const auto* mission = session_.mission()) {
            renderer_.rescue(world.bodies[RescueMission::shipId], static_cast<float>(mission->yaw()),
                             static_cast<float>(mission->pitch()), mission->sequenceTime(), mission->stage());
        } else {
            renderer_.overlays(simulation, overlays_);
            if (node) renderer_.treeOverlay(world, *node, treePlanes_, treeRoles_);
        }
        EndMode3D();

        if (screen_ == Screen::menu) drawMenu();
        else {
            if (screen_ == Screen::sandbox) {
                if (node) drawTreeLinks(camera, *node);
                drawExplorer(inspecting);
            }
            else drawRescue(camera);
            drawHeader();
            drawFooter();
            drawNotice();
        }
        EndDrawing();
        if (screen_ == Screen::sandbox) session_.recordFrame(GetFrameTime());

        if (treePendingFocus_) focusTreeNode(*std::exchange(treePendingFocus_, std::nullopt));
        if (pendingAlgorithm_) {
            const auto algorithm = *std::exchange(pendingAlgorithm_, std::nullopt);
            guarded([&] { restartExplorer(session_.settings(), algorithm); });
        }
        if (pendingAction_) perform(*std::exchange(pendingAction_, std::nullopt));
    }

private:
    const core::Body& ship() const { return session_.simulation().world().bodies[RescueMission::shipId]; }
    DockTelemetry dockTelemetry() { return session_.mission()->telemetry(ship()); }

    void resetView() {
        if (screen_ == Screen::sandbox) {
            const auto bounds = std::get<FieldSettings>(session_.simulation().config().scene).spawnBounds;
            const auto half = static_cast<float>(bounds.max.x);
            freeCamera_.place({half * 1.19f, half * 0.83f, half * 2.1f}, {}, std::max(14.0f, half * 0.8f));
        } else if (screen_ == Screen::rescue) {
            const auto chase = chaseView();
            freeCamera_.place(chase.position, chase.target, 22);
        }
    }

    void resetTree() {
        treeTick_.reset();
        treePath_.clear();
        treeDepth_ = 0;
        treeSelection_ = 0;
        treeSliderHeld_ = false;
        treeNeedsFrame_ = true;
    }

    const KDTreeDebugNode* inspectedNode() const {
        if (treeDebug_.kdNodes.empty()) return nullptr;
        return &treeDebug_.kdNodes[treeNodesAtDepth_.empty() ? treeRoot_ : treeNodesAtDepth_[treeSelection_]];
    }

    void frameTreeRegion(const AABB& region) {
        const auto camera = freeCamera_.view();
        const auto direction = Vector3Normalize(Vector3Subtract(camera.target, camera.position));
        const auto right = Vector3Normalize(Vector3CrossProduct(direction, camera.up));
        const auto up = Vector3CrossProduct(right, direction);
        const auto center = asVector((region.min + region.max) * 0.5);
        const auto half = asVector((region.max - region.min) * 0.5);
        const auto sceneWidth = static_cast<float>(GetScreenWidth()) - explorerPanelWidth - metricsWidth - 4 * margin;
        const auto sceneHeight = static_cast<float>(GetScreenHeight()) - topHeight - footerHeight;
        const auto pixelSlope = std::tan(camera.fovy * DEG2RAD * 0.5f) / GetScreenHeight();
        float distance = 4.0f;
        // Fit each corner into the area between the inspector panels at its projected depth.
        for (int x : {-1, 1})
            for (int y : {-1, 1})
                for (int z : {-1, 1}) {
                    const Vector3 corner{half.x * x, half.y * y, half.z * z};
                    const auto projected = std::max(std::abs(Vector3DotProduct(corner, right)) / (pixelSlope * sceneWidth),
                                                    std::abs(Vector3DotProduct(corner, up)) / (pixelSlope * sceneHeight));
                    distance = std::max(distance, projected - Vector3DotProduct(corner, direction));
                }
        freeCamera_.place(Vector3Subtract(center, Vector3Scale(direction, distance)), center, freeCamera_.speed);
        freeView_ = true;
    }

    void focusTreeNode(std::size_t index) {
        const auto& nodes = treeDebug_.kdNodes;
        treePath_.clear();
        for (std::size_t current = 0; current != index;) {
            const auto& node = nodes[current];
            const bool goRight = !node.left || index >= nodes[*node.left].subtreeEnd;
            treePath_.push_back(goRight);
            current = *(goRight ? node.right : node.left);
        }
        treeDepth_ = nodes[index].depth;
        treeSelection_ = 0;
        frameTreeRegion(nodes[index].region);
    }

    void prepareTree(const Simulation& simulation) {
        const auto tick = simulation.metrics().stepIndex;
        if (treeTick_ != tick) {
            treeDebug_ = simulation.debug();
            treeTick_ = tick;
        }
        const auto& nodes = treeDebug_.kdNodes;
        if (nodes.empty()) return;

        treeRoot_ = 0;
        std::size_t pathSize = 0;
        for (bool goRight : treePath_) {
            const auto& node = nodes[treeRoot_];
            const auto child = goRight ? node.right : node.left;
            if (!child) break;
            treeRoot_ = *child;
            ++pathSize;
        }
        treePath_.resize(pathSize);
        const auto& root = nodes[treeRoot_];
        treeMaxDepth_ = root.depth;
        for (std::size_t i = treeRoot_; i < root.subtreeEnd; ++i)
            if (nodes[i].split) treeMaxDepth_ = std::max(treeMaxDepth_, nodes[i].depth);
        treeDepth_ = std::clamp(treeDepth_, root.depth, treeMaxDepth_);

        treeNodesAtDepth_.clear();
        for (std::size_t i = treeRoot_; i < root.subtreeEnd; ++i)
            if (nodes[i].split && nodes[i].depth == treeDepth_) treeNodesAtDepth_.push_back(i);
        const auto choices = treeNodesAtDepth_.size();
        treeSelection_ = choices ? std::min(treeSelection_, choices - 1) : 0;
        const auto& selected = *inspectedNode();
        treePlanes_.clear();
        for (std::size_t i = treeRoot_; i < root.subtreeEnd; ++i) {
            const auto& node = nodes[i];
            if (node.split && node.depth <= treeDepth_ && &node != &selected) treePlanes_.push_back(&node);
        }

        treeRoles_.assign(simulation.world().bodies.size(), TreeBody::outside);
        const auto mark = [&](const KDTreeDebugNode& node, TreeBody role) {
            for (auto i = node.begin; i < node.end; ++i) treeRoles_[treeDebug_.kdBodyOrder[i]] = role;
            return node.end - node.begin;
        };
        const auto markChild = [&](std::optional<std::size_t> child, TreeBody role) {
            std::size_t count = 0;
            if (child)
                for (auto i = *child; i < nodes[*child].subtreeEnd; ++i) count += mark(nodes[i], role);
            return count;
        };
        treeLocalBodies_ = mark(selected, selected.split ? TreeBody::crossing : TreeBody::leaf);
        treeLeftBodies_ = markChild(selected.left, TreeBody::left);
        treeRightBodies_ = markChild(selected.right, TreeBody::right);
        if (std::exchange(treeNeedsFrame_, false)) frameTreeRegion(root.region);
    }

    void advance(float dt, const FlightInput& input) {
        if (singleStep_) {
            session_.stepOnce(input);
            return;
        }
        // Leave time for input and drawing when thousands of brute-force pairs make ticks expensive.
        const auto lastTick = session_.simulation().metrics().totalStep.count();
        double frameSeconds = dt;
        if (lastTick > 0) {
            const auto budget = std::max(1.0, std::floor(0.011 / lastTick));
            frameSeconds = std::min(frameSeconds, budget * session_.simulation().config().fixedStep);
        }
        session_.advance(frameSeconds, input);
    }

    void openMenu() {
        session_.startRescue();
        screen_ = Screen::menu;
        leaveMouseLook();
        seedFocused_ = false;
        cinema_ = impactTime_ = noticeTime_ = 0;
    }

    void openRescue() {
        session_.startRescue();
        screen_ = Screen::rescue;
        session_.setPaused(false);
        freeView_ = false;
        cinema_ = impactTime_ = noticeTime_ = 0;
        resetView();
    }

    void openExplorer() {
        const auto settings = session_.settings();
        session_.startSandbox(settings, explorerAlgorithm_);
        screen_ = Screen::sandbox;
        draft_ = settings;
        seedText_ = std::to_string(settings.seed);
        threadSliderHeld_ = false;
        freeView_ = true;
        resetTree();
        resetView();
        notify("Seeded field ready at tick 0.");
    }

    void restartExplorer(const SandboxSettings& settings, Algorithm algorithm) {
        session_.startSandbox(settings, algorithm);
        explorerAlgorithm_ = algorithm;
        resetTree();
        resetView();
        notify("Cold restart complete. Field paused at tick 0.");
    }

    template <typename Operation>
    void guarded(Operation operation) {
        try {
            operation();
        } catch (const std::exception& error) {
            notify(error.what(), rose);
        }
    }

    void notify(std::string message, Color color = cyan) {
        notice_ = std::move(message);
        noticeColor_ = color;
        noticeTime_ = 3.4f;
    }

    bool readSeed(std::uint64_t& seed) const {
        const auto end = seedText_.data() + seedText_.size();
        const auto parsed = std::from_chars(seedText_.data(), end, seed);
        return parsed.ec == std::errc{} && parsed.ptr == end;
    }

    void perform(Action action) {
        guarded([&] {
            switch (action) {
            case Action::menu: openMenu(); break;
            case Action::rescue: openRescue(); break;
            case Action::explore: openExplorer(); break;
            case Action::pause: session_.setPaused(!session_.paused()); break;
            case Action::tick: singleStep_ = session_.paused(); break;
            case Action::reset:
                session_.restart();
                resetTree();
                resetView();
                if (screen_ == Screen::rescue) {
                    session_.setPaused(false);
                    cinema_ = impactTime_ = 0;
                    notify("Rescue flight restarted.");
                } else {
                    notify("Same seed and settings. Field paused at tick 0.");
                }
                break;
            case Action::camera:
                freeView_ = !freeView_;
                if (freeView_ && screen_ == Screen::rescue) resetView();
                break;
            case Action::apply: {
                auto next = draft_;
                if (readSeed(next.seed)) {
                    restartExplorer(next, explorerAlgorithm_);
                    draft_ = next;
                } else {
                    notify("Enter a seed between 0 and 18446744073709551615.", rose);
                }
                seedFocused_ = false;
                break;
            }
            case Action::mute: muted_ = !muted_; break;
            case Action::quit: running_ = false; break;
            }
        });
    }

    void keys() {
        if (IsKeyPressed(KEY_ESCAPE)) {
            if (seedFocused_) seedFocused_ = false;
            else perform(screen_ == Screen::menu ? Action::quit : Action::menu);
            return;
        }
        if (seedFocused_) {
            if ((IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL)) && IsKeyPressed(KEY_A))
                seedText_.clear();
            if (!seedText_.empty() && (IsKeyPressed(KEY_BACKSPACE) || IsKeyPressedRepeat(KEY_BACKSPACE)))
                seedText_.pop_back();
            for (int ch = GetCharPressed(); ch; ch = GetCharPressed())
                if (ch >= '0' && ch <= '9' && seedText_.size() < 20) seedText_ += static_cast<char>(ch);
            if (IsKeyPressed(KEY_ENTER)) perform(Action::apply);
            return;
        }
        if (IsKeyPressed(KEY_M)) perform(Action::mute);
        if (screen_ == Screen::menu) {
            if (IsKeyPressed(KEY_ONE) || IsKeyPressed(KEY_ENTER)) perform(Action::rescue);
            else if (IsKeyPressed(KEY_TWO)) perform(Action::explore);
            return;
        }
        if (IsKeyPressed(KEY_P) || (screen_ == Screen::sandbox && IsKeyPressed(KEY_SPACE))) perform(Action::pause);
        if (IsKeyPressed(KEY_N)) perform(Action::tick);
        if (IsKeyPressed(KEY_R)) perform(Action::reset);
        if (IsKeyPressed(KEY_TAB)) perform(Action::camera);
        if (IsKeyPressed(KEY_HOME)) resetView();
        if (screen_ == Screen::rescue && !session_.paused() && !freeView_ && IsKeyPressed(KEY_F)) {
            if (session_.mission()->stage() == RescueStage::approach && !dockTelemetry().aligned)
                notify("Match dock position, heading and speed to latch.", amber);
            else session_.mission()->requestExtraction();
        }
    }

    Vector2 cameraMouse(bool inScene) {
        if (!inScene || !IsMouseButtonDown(MOUSE_BUTTON_RIGHT) || !IsWindowFocused()) {
            leaveMouseLook();
            return {};
        }
        if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
            const float right = static_cast<float>(GetScreenWidth()) -
                                (screen_ == Screen::sandbox ? explorerPanelWidth + margin : 0);
            if (hovered({0, topHeight, right, static_cast<float>(GetScreenHeight()) - topHeight - footerHeight})) {
                looking_ = true;
                DisableCursor();
                return {};
            }
        }
        return looking_ ? GetMouseDelta() : Vector2{};
    }

    void leaveMouseLook() {
        if (!looking_) return;
        EnableCursor();
        looking_ = false;
    }

    Camera3D chaseView() {
        const auto* mission = session_.mission();
        const auto center = asVector(ship().getPosition());
        const auto forward = asVector(mission->forward());
        const auto position = Vector3Add(Vector3Subtract(center, Vector3Scale(forward, 21)), {0, 5.0f, 0});
        const auto target = Vector3Add(center, Vector3Scale(forward, 12));
        const auto cinematic = Vector3Add(center, {15, 8, 13});
        const auto dock = asVector(RescueMission::dock + Vec3{0, -1.7, 0});
        return {Vector3Lerp(position, cinematic, cinema_), Vector3Lerp(target, dock, cinema_), up,
                std::lerp(54.0f, 42.0f, cinema_), CAMERA_PERSPECTIVE};
    }

    Camera3D view() {
        if (screen_ == Screen::menu) {
            const auto center = asVector(ship().getPosition());
            const auto sway = static_cast<float>(std::sin(GetTime() * 0.26));
            return {Vector3Add(center, {-17 + sway * 2.5f, 9.5f, 24}),
                    Vector3Add(center, {-7.8f, 0, -3}), up, 39, CAMERA_PERSPECTIVE};
        }
        if (freeView_) return freeCamera_.view();
        if (screen_ == Screen::rescue) return chaseView();
        const auto bodies = session_.simulation().world().bodies;
        const auto p = asVector(bodies.front().getPosition());
        return {Vector3Add(p, {7, 4, 13}), p, up, 52, CAMERA_PERSPECTIVE};
    }

    void queueButton(Rectangle bounds, const char* caption, Action action, bool selected = false, bool enabled = true) {
        if (button(bounds, caption, selected, enabled)) pendingAction_ = action;
    }

    void drawMenu() {
        const auto height = static_cast<float>(GetScreenHeight());
        const auto width = static_cast<float>(GetScreenWidth());
        const auto top = std::max(78.0f, height * 0.19f);
        DrawRectangleGradientH(0, 0, static_cast<int>(width * 0.76f), static_cast<int>(height), {4, 11, 21, 255},
                               {4, 11, 21, 0});
        DrawRectangleGradientV(0, static_cast<int>(height - 160), static_cast<int>(width), 160, {4, 11, 21, 0}, ink);
        box({68, top - 28, 44, 3}, cyan);
        label("SALVAGE", 64, top, 80);
        label("BELT", 64, top + 79, 80, cyan);
        label("Fly a rescue through Saturn's rings.", 70, top + 177, 22, palette::text);

        drawMenuOption({70, top + 234, 420, 66}, "Rescue flight", "Recover an evacuation pod from a merchant wreck.",
                       "1", Action::rescue, cyan);
        drawMenuOption({70, top + 312, 420, 66}, "Algorithm Explorer", "Compare collision strategies in a seeded field.",
                       "2", Action::explore, blue);
        queueButton({70, height - 65, 118, 32}, muted_ ? "Sound off" : "Sound on", Action::mute);
        queueButton({width - 148, height - 65, 78, 32}, "Quit", Action::quit);
    }

    void drawMenuOption(Rectangle bounds, const char* title, const char* description, const char* shortcut,
                        Action action, Color accent) {
        const bool hot = hovered(bounds);
        card(bounds, hot ? Color{28, 55, 69, 251} : Color{12, 26, 41, 245});
        box({bounds.x, bounds.y, 3, bounds.height}, accent);
        label(title, bounds.x + 18, bounds.y + 12, 22, hot ? accent : palette::text);
        label(description, bounds.x + 18, bounds.y + 39, 15, muted);
        rightLabel(shortcut, bounds.x + bounds.width - 16, bounds.y + 15, 16, accent);
        if (hot && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) pendingAction_ = action;
    }

    void drawHeader() {
        const auto width = static_cast<float>(GetScreenWidth());
        box({0, 0, width, topHeight}, {8, 18, 31, 249});
        box({0, topHeight - 1, width, 1}, line);
        queueButton({margin, 14, 88, 34}, "Menu", Action::menu);
        box({131, 17, 1, 28}, line);
        label(screen_ == Screen::rescue ? "Rescue flight" : "Algorithm Explorer", 148, 19, 23);
        rightLabel(freeView_ ? "FREE CAMERA" : screen_ == Screen::rescue ? "CHASE CAMERA" : "FOLLOWING BODY 0",
                   width - 155, 24, 14, muted);
        queueButton({width - 128, 14, 104, 34}, muted_ ? "Sound off" : "Sound on", Action::mute);
    }

    void drawFooter() {
        const auto width = static_cast<float>(GetScreenWidth());
        const auto y = static_cast<float>(GetScreenHeight()) - footerHeight;
        box({0, y, width, footerHeight}, {8, 18, 31, 251});
        box({0, y, width, 1}, line);
        queueButton({margin, y + 11, 93, 32}, session_.paused() ? "Run [P]" : "Pause [P]", Action::pause,
                    session_.paused());
        queueButton({126, y + 11, 90, 32}, "Step [N]", Action::tick, false, session_.paused());
        queueButton({225, y + 11, 95, 32}, "Reset [R]", Action::reset);
        queueButton({329, y + 11, 123, 32}, "Camera [Tab]", Action::camera);
        const char* hint = freeView_ ? "WASD / Q E move    RMB look    Shift boost    Home reframe"
            : screen_ == Screen::rescue ? "WASD thrust    Q/E altitude    RMB / arrows steer    Space brake"
                                       : "Tab returns to free camera";
        rightLabel(hint, width - margin, y + 20, 14, muted);
    }

    void drawNotice() const {
        if (noticeTime_ <= 0) return;
        const float y = static_cast<float>(GetScreenHeight()) - footerHeight - (screen_ == Screen::rescue ? 131 : 51);
        const bool inspector = screen_ == Screen::sandbox && overlays_.index && explorerAlgorithm_ == Algorithm::kdTree;
        const float x = inspector ? metricsWidth + 2 * margin : margin;
        const int width = MeasureText(notice_.c_str(), 15);
        const float maximum = static_cast<float>(GetScreenWidth()) - x -
                              (screen_ == Screen::sandbox ? explorerPanelWidth + 2 * margin : margin);
        const float cardWidth = std::min(static_cast<float>(width) + 30, maximum);
        card({x, y, cardWidth, 34});
        BeginScissorMode(static_cast<int>(x), static_cast<int>(y), static_cast<int>(cardWidth - 7), 34);
        label(notice_, x + 14, y + 9, 15, noticeColor_);
        EndScissorMode();
    }

    void drawMetrics(float x, float y) const {
        const auto& simulation = session_.simulation();
        const auto metrics = simulation.metrics();
        const auto& d = metrics.detection;
        constexpr float width = metricsWidth;
        card({x, y, width, metricsHeight});
        label("Live metrics", x + 15, y + 12, 22);
        rightLabel(std::format("Live {} FPS", GetFPS()), x + width - 15, y + 10, 14, cyan);
        const auto averageFps = session_.averageFps();
        rightLabel(averageFps > 0 ? std::format("Avg {:.1f} FPS", averageFps) : "Avg FPS  -",
                   x + width - 15, y + 25, 14, muted);
        box({x + 15, y + 42, width - 30, 1}, line);
        float row = y + 52;
        auto item = [&](const char* name, const std::string& value, Color accent = palette::text) {
            label(name, x + 15, row, 14, muted);
            rightLabel(value, x + width - 15, row, 14, accent);
            row += 16;
        };
        auto microseconds = [](core::Duration time) { return std::format("{:.1f} us", time.count() * 1e6); };
        const auto settings = session_.settings();
        const auto simulated = session_.simulatedSeconds();
        const auto elapsed = session_.wallClockSeconds();
        item("Algorithm", algorithmLabel(simulation.config().algorithm), cyan);
        item("CPU threads", std::to_string(simulation.config().workers));
        item("Tick", std::to_string(metrics.stepIndex), cyan);
        item("Simulated time", std::format("{:.3f} s", simulated));
        item("Wall-clock time", elapsed > 0 && elapsed < 0.001 ? "<0.001 s" : std::format("{:.3f} s", elapsed));
        item("Real-time factor", elapsed > 0 ? std::format("{:.2f}x", simulated / elapsed) : "-", cyan);
        row += 6;
        item("Bodies", std::to_string(simulation.world().bodies.size()));
        item("AABB tests this tick", std::to_string(d.pairsExamined));
        item("AABB tests accumulated", std::to_string(metrics.totalPairsExamined));
        item("Candidates (raw / unique)", std::format("{} / {}", d.rawCandidates, d.uniqueCandidates), amber);
        item("Confirmed contacts", std::to_string(d.contacts), rose);
        row += 6;
        item("Index setup", microseconds(metrics.initialization));
        item("Index maintenance", microseconds(d.maintenance));
        item("Pair search / normalize", std::format("{:.1f} / {:.1f} us", d.search.count() * 1e6, d.normalization.count() * 1e6));
        item("Narrow phase", microseconds(d.narrowPhase));
        item("Detection / full tick", std::format("{:.1f} / {:.1f} us", d.total.count() * 1e6, metrics.totalStep.count() * 1e6));
        item("Peak collision buffers", std::format("{:.1f} KiB est.", static_cast<double>(metrics.peakCollisionBufferBytes) / 1024));
        row += 6;
        label(std::format("{} / drift +/-{:.0f} u/s", densityLabels[static_cast<unsigned>(settings.density)], settings.drift),
              x + 15, row, 14, muted);
        label(std::format("Seed {}", settings.seed), x + 15, row + 18, 14, cyan);
    }

    void drawSeed(Rectangle edit) {
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) seedFocused_ = hovered(edit);
        box(edit, {8, 17, 29, 255});
        std::uint64_t seed{};
        const auto valid = readSeed(seed);
        DrawRectangleLinesEx(edit, 1, !valid ? rose : seedFocused_ ? cyan : line);
        label(seedText_, edit.x + 7, edit.y + 7, 14);
        if (seedFocused_ && std::fmod(GetTime(), 1.0) < 0.54) {
            const float cursor = edit.x + 7 + static_cast<float>(MeasureText(seedText_.c_str(), 14));
            box({std::min(edit.x + edit.width - 4, cursor + 2), edit.y + 6, 1, 15}, cyan);
        }
    }

    void drawThreadSelector(float x, float y) {
        const auto range = threadLimit_ - 1;
        const Rectangle track{x + 139, y + 13, 100, 3};
        const Rectangle hit{track.x - 6, y, track.width + 12, 28};
        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) threadSliderHeld_ = false;
        if (range && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && hovered(hit)) threadSliderHeld_ = true;
        if (threadSliderHeld_) {
            const auto ratio = std::clamp((GetMousePosition().x - track.x) / track.width, 0.0f, 1.0f);
            draft_.workers = 1 + static_cast<std::size_t>(std::llround(ratio * static_cast<double>(range)));
        }
        if (button({x + 100, y, 26, 28}, "-", false, draft_.workers > 1)) --draft_.workers;
        if (button({x + 290, y, 26, 28}, "+", false, draft_.workers < threadLimit_)) ++draft_.workers;
        const auto offset = range ? track.width * static_cast<float>(draft_.workers - 1) / static_cast<float>(range)
                                  : 0.0f;
        box(track, line);
        box({track.x, track.y, offset, track.height}, cyan);
        DrawCircleV({track.x + offset, track.y + 1}, 6, range ? cyan : muted);
        label("CPU threads", x, y + 7, 14, muted);
        rightLabel(std::to_string(draft_.workers), x + 280, y + 7, 15);
    }

    void drawTreeLinks(const Camera3D& camera, const KDTreeDebugNode& node) {
        if (looking_ || !node.split) return;
        const float left = metricsWidth + 2 * margin;
        const float right = GetScreenWidth() - explorerPanelWidth - 2 * margin;
        const Rectangle viewport{left, topHeight + 8, right - left,
                                 static_cast<float>(GetScreenHeight()) - topHeight - footerHeight - 66};
        const auto viewDirection = Vector3Subtract(camera.target, camera.position);
        const auto marker = [&](std::optional<std::size_t> child) -> std::optional<Rectangle> {
            if (!child) return std::nullopt;
            const auto& region = treeDebug_.kdNodes[*child].region;
            const auto center = asVector((region.min + region.max) * 0.5);
            if (Vector3DotProduct(Vector3Subtract(center, camera.position), viewDirection) <= 0) return std::nullopt;
            const auto p = GetWorldToScreen(center, camera);
            const Rectangle bounds{p.x - 39, p.y - 13, 78, 26};
            if (!CheckCollisionPointRec({bounds.x, bounds.y}, viewport) ||
                !CheckCollisionPointRec({bounds.x + bounds.width, bounds.y + bounds.height}, viewport))
                return std::nullopt;
            return bounds;
        };
        const auto leftLink = marker(node.left);
        const auto rightLink = marker(node.right);
        if (leftLink && rightLink && CheckCollisionRecs(*leftLink, *rightLink)) return;
        if (leftLink && button(*leftLink, "Left")) {
            treePendingFocus_ = node.left;
        }
        if (rightLink && button(*rightLink, "Right")) {
            treePendingFocus_ = node.right;
        }
        if (leftLink) DrawRectangleLinesEx(*leftLink, 1, treeLeftColor);
        if (rightLink) DrawRectangleLinesEx(*rightLink, 1, treeRightColor);
    }

    void drawTreeInspector(float x, float y) {
        card({x, y, metricsWidth, 185});
        x += 15;
        constexpr float content = metricsWidth - 30;
        label("Tree depth", x, y + 10, 19);
        const auto* node = inspectedNode();
        if (!node) {
            label("The field is empty.", x, y + 42, 14, muted);
            return;
        }
        const auto rootDepth = treeDebug_.kdNodes[treeRoot_].depth;
        const auto range = treeMaxDepth_ - rootDepth;
        const Rectangle track{x + 7, y + 41, content - 14, 3};
        const Rectangle hit{x, y + 32, content, 22};
        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) treeSliderHeld_ = false;
        if (range && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && hovered(hit)) treeSliderHeld_ = true;
        if (treeSliderHeld_) {
            const auto ratio = std::clamp((GetMousePosition().x - track.x) / track.width, 0.0f, 1.0f);
            const auto depth = rootDepth + static_cast<unsigned>(std::lround(ratio * range));
            if (depth != treeDepth_) {
                treeDepth_ = depth;
                treeSelection_ = 0;
            }
        }
        rightLabel(std::format("{} / {}", treeDepth_, treeMaxDepth_), x + content, y + 13, 15, cyan);
        box(track, line);
        const float span = range ? track.width * (treeDepth_ - rootDepth) / range : 0.0f;
        if (span > 0) box({track.x, track.y, span, track.height}, cyan);
        DrawCircleV({track.x + span, track.y + 1}, 6, range ? cyan : muted);

        label("Axes", x, y + 58, 13, muted);
        for (std::size_t axis = 0; axis < treeAxisColors.size(); ++axis)
            label(std::string(1, "XYZ"[axis]), x + 42 + 21 * axis, y + 58, 13, treeAxisColors[axis]);
        const auto split = node->split ? std::format("{} split", "XYZ"[node->split->axis]) : "Leaf";
        label(split, x, y + 82, 16, node->split ? treeAxisColors[node->split->axis] : palette::text);
        if (treeNodesAtDepth_.size() > 1) {
            const auto selected = std::format("{} / {}", treeSelection_ + 1, treeNodesAtDepth_.size());
            label(selected, x + content - 91, y + 83, 13, muted);
            if (button({x + content - 123, y + 76, 24, 24}, "<", false, treeSelection_ > 0)) --treeSelection_;
            if (button({x + content - 24, y + 76, 24, 24}, ">", false, treeSelection_ + 1 < treeNodesAtDepth_.size()))
                ++treeSelection_;
        }

        std::string path{"Root"};
        for (bool goRight : treePath_) path += goRight ? " > R" : " > L";
        label(path, x, y + 107, 12, muted);
        if (button({x, y + 126, 80, 27}, "Parent", false, !treePath_.empty())) {
            std::size_t parent = 0;
            for (std::size_t i = 0; i + 1 < treePath_.size(); ++i) {
                const auto& ancestor = treeDebug_.kdNodes[parent];
                parent = *(treePath_[i] ? ancestor.right : ancestor.left);
            }
            treePendingFocus_ = parent;
        }
        const auto left = std::format("Left {}", treeLeftBodies_);
        const auto right = std::format("Right {}", treeRightBodies_);
        if (button({x + 87, y + 126, 87, 27}, left.c_str(), false, node->left.has_value()))
            treePendingFocus_ = node->left;
        if (button({x + 181, y + 126, 95, 27}, right.c_str(), false, node->right.has_value()))
            treePendingFocus_ = node->right;
        if (node->left) DrawRectangleLinesEx({x + 87, y + 126, 87, 27}, 1, treeLeftColor);
        if (node->right) DrawRectangleLinesEx({x + 181, y + 126, 95, 27}, 1, treeRightColor);
        const auto local = node->split ? std::format("{} touch / cross and stay here", treeLocalBodies_)
                                      : std::format("{} bodies in this leaf", treeLocalBodies_);
        label(local, x, y + 163, 13, node->split ? amber : palette::text);
    }

    void drawExplorer(bool inspecting) {
        const auto width = static_cast<float>(GetScreenWidth());
        const auto y = topHeight + 18;
        const auto x = width - margin - explorerPanelWidth;
        constexpr float content = explorerPanelWidth - 32;
        const auto left = x + 16;
        card({x, y, explorerPanelWidth, 575});
        label("Broad phase", left, y + 13, 22);
        for (std::size_t i = 0; i < algorithms.size(); ++i) {
            const Rectangle bounds{left, y + 46 + static_cast<float>(i) * 35, content, 29};
            if (button(bounds, algorithmLabels[i], explorerAlgorithm_ == algorithms[i]) &&
                explorerAlgorithm_ != algorithms[i])
                pendingAlgorithm_ = algorithms[i];
        }
        label("Planned  /  Spatial hash grid, Dynamic BVH", left, y + 154, 13, muted);

        box({left, y + 179, content, 1}, line);
        label("Next run", left, y + 190, 20);
        label("Seed", left, y + 222, 14, muted);
        label("Bodies", left + 194, y + 222, 14, muted);
        drawSeed({left, y + 242, 183, 28});
        const auto count = std::ranges::find(bodyCounts, draft_.bodies) - bodyCounts.begin();
        if (button({left + 194, y + 242, 26, 28}, "-", false, count > 0))
            draft_.bodies = bodyCounts[static_cast<std::size_t>(count - 1)];
        label(std::to_string(draft_.bodies), left + 228, y + 249, 15);
        if (button({left + content - 26, y + 242, 26, 28}, "+", false,
                   count < static_cast<std::ptrdiff_t>(bodyCounts.size() - 1)))
            draft_.bodies = bodyCounts[static_cast<std::size_t>(count + 1)];

        label("Density", left, y + 284, 14, muted);
        label("Initial drift", left + 164, y + 284, 14, muted);
        const auto density = static_cast<unsigned>(draft_.density);
        if (button({left, y + 303, 153, 28}, densityLabels[density]))
            draft_.density = static_cast<Density>((density + 1) % densityLabels.size());
        const auto drift = static_cast<std::size_t>(std::ranges::find(driftSpeeds, draft_.drift) - driftSpeeds.begin());
        const auto speed = std::format("+/-{:.0f} u/s", draft_.drift);
        if (button({left + 164, y + 303, content - 164, 28}, speed.c_str()))
            draft_.drift = driftSpeeds[(drift + 1) % driftSpeeds.size()];
        drawThreadSelector(left, y + 343);
        auto edited = draft_;
        const bool valid = readSeed(edited.seed);
        queueButton({left, y + 383, content, 34}, "Apply and restart", Action::apply,
                    valid && edited != session_.settings(), valid);

        box({left, y + 431, content, 1}, line);
        label("Overlays", left, y + 442, 20);
        check({left, y + 472, 153, 24}, "Colliders", overlays_.shapes, cyan);
        check({left + 157, y + 472, 159, 24}, "AABBs", overlays_.aabbs, muted);
        check({left, y + 498, 153, 24}, "Candidates", overlays_.pairs, amber);
        check({left + 157, y + 498, 159, 24}, "Contacts", overlays_.contacts, rose);
        const auto index = indexLabel(explorerAlgorithm_);
        if (explorerAlgorithm_ == Algorithm::bruteForce)
            label("All-pairs scan", left + 3, y + 530, 14, muted);
        else
            check({left, y + 524, content, 24}, index.data(), overlays_.index, blue);
        label(std::format("Draw caps  /  index {}  pairs {}  contacts {}",
                         indexDrawLimit, pairDrawLimit, contactDrawLimit), left, y + 556, 11, muted);
        drawMetrics(margin, y);
        if (inspecting) drawTreeInspector(margin, y + metricsHeight + 10);
    }

    void drawBeacon(const Camera3D& camera, const DockTelemetry& telemetry, RescueStage stage) const {
        if (stage != RescueStage::approach) return;
        const float width = static_cast<float>(GetScreenWidth());
        const float height = static_cast<float>(GetScreenHeight());
        const auto marker = asVector(RescueMission::dock);
        const auto viewDir = Vector3Normalize(Vector3Subtract(camera.target, camera.position));
        const auto offset = Vector3Subtract(marker, camera.position);
        const auto right = Vector3Normalize(Vector3CrossProduct(viewDir, camera.up));
        const auto cameraUp = Vector3CrossProduct(right, viewDir);
        const auto tint = telemetry.aligned ? cyan : amber;
        const auto projected = GetWorldToScreen(marker, camera);
        const Rectangle safe{306, topHeight + 44, width - 359, height - topHeight - footerHeight - 95};
        if (Vector3DotProduct(offset, viewDir) > 0 && CheckCollisionPointRec(projected, safe)) {
            renderer_.icon(telemetry.aligned ? RescueIcon::aligned : RescueIcon::wreck, projected,
                           telemetry.range < 30 ? 75.0f : 49.0f, tint);
            const auto caption = std::format("{:.0f} u", telemetry.range);
            label(caption, projected.x + 24, projected.y + 2, 15, tint);
        } else {
            const auto dx = Vector3DotProduct(offset, right);
            const auto dy = -Vector3DotProduct(offset, cameraUp);
            const auto angle = std::abs(dx) + std::abs(dy) > 0.001f ? std::atan2(dx, -dy) : std::numbers::pi_v<float>;
            const Vector2 center{safe.x + safe.width / 2, safe.y + safe.height / 2};
            const auto sin = std::sin(angle);
            const auto cos = std::cos(angle);
            const auto radius = std::min((safe.width / 2) / std::max(std::abs(sin), 0.001f),
                                         (safe.height / 2) / std::max(std::abs(cos), 0.001f));
            renderer_.icon(RescueIcon::direction, {center.x + sin * radius, center.y - cos * radius}, 57, tint,
                           angle * radiansToDegrees);
        }
    }

    void drawRescue(const Camera3D& camera) {
        const auto telemetry = dockTelemetry();
        const auto& mission = *session_.mission();
        const auto stage = mission.stage();
        drawBeacon(camera, telemetry, stage);
        const auto y = topHeight + 20;
        const bool docking = stage == RescueStage::approach && telemetry.range < 36;
        card({margin, y, 260, docking ? 260.0f : 150.0f});
        renderer_.icon(docking ? RescueIcon::align : RescueIcon::wreck, {margin + 31, y + 29}, 46, cyan);
        label("Wreck telemetry", margin + 55, y + 19, 21);
        float row = y + 55;
        const auto metric = [&](const char* name, const std::string& value, Color color = palette::text) {
            label(name, margin + 15, row, 15, muted);
            rightLabel(value, margin + 245, row, 15, color);
            row += 24;
        };
        metric("Range to anchor", std::format("{:.1f} u", telemetry.range), cyan);
        metric("Closing speed", std::format("{:+.1f} u/s", telemetry.closingSpeed));
        metric("Ship speed", std::format("{:.1f} u/s", telemetry.speed),
               docking && telemetry.speed > RescueMission::dockSpeedLimit ? amber : palette::text);
        if (docking) {
            box({margin + 15, row + 4, 230, 1}, line);
            row += 14;
            metric("Lateral offset", std::format("{:.1f} / {:.1f} u", telemetry.horizontal, RescueMission::dockRadius),
                   telemetry.horizontal <= RescueMission::dockRadius ? cyan : amber);
            metric("Height error", std::format("{:+.1f} / {:.1f} u", telemetry.altitude, RescueMission::dockHeightTolerance),
                   std::abs(telemetry.altitude) <= RescueMission::dockHeightTolerance ? cyan : amber);
            metric("Heading / pitch", std::format("{:.0f} / {:.0f} deg", telemetry.headingError * radiansToDegrees,
                                                 RescueMission::dockHeadingTolerance * radiansToDegrees),
                   telemetry.headingError <= RescueMission::dockHeadingTolerance ? cyan : amber);
            label(std::format("Docking speed limit  {:.2f} u/s", RescueMission::dockSpeedLimit), margin + 15, row + 3, 14, muted);
        }
        if (mission.nearbyHazard() || impactTime_ > 0) {
            const auto w = static_cast<float>(GetScreenWidth());
            card({w - 266, y, 242, 44}, {40, 26, 30, 246});
            label(impactTime_ > 0 ? "Hull contact" : "Collision warning", w - 249, y + 13, 18, rose);
        }

        const auto bottom = static_cast<float>(GetScreenHeight()) - footerHeight - 87;
        const auto center = static_cast<float>(GetScreenWidth()) / 2;
        const Rectangle task{center - 230, bottom, 460, 64};
        card(task);
        const double time = mission.sequenceTime();
        const auto icon = stage == RescueStage::complete ? RescueIcon::complete
                        : stage == RescueStage::extraction ? RescueIcon::transfer
                        : telemetry.aligned ? RescueIcon::aligned : RescueIcon::align;
        renderer_.icon(icon, {task.x + 32, task.y + 29}, 48, telemetry.aligned ? cyan : amber);
        std::string_view title = "Approach the transfer deck";
        std::string_view detail = "Follow the beacon and brake before reaching the wreck.";
        if (stage == RescueStage::complete) {
            title = "Crew aboard";
            detail = "Evacuation pod secured. Fly clear or reset the mission.";
        } else if (stage == RescueStage::extraction) {
            title = time == 0 ? "Docking latch engaged" : time < 2 ? "Lowering extraction lift"
                : time < 4 ? "Transferring evacuation pod" : "Retracting lift";
            detail = "Station keeping active";
            box({task.x, task.y + task.height - 3,
                 task.width * static_cast<float>(time / RescueMission::liftDuration), 3}, cyan);
        } else if (telemetry.aligned) {
            title = "Ready to extract";
            detail = freeView_ ? "Return to chase camera to latch the docking rig." : "Press F to latch the docking rig.";
        } else if (docking) {
            title = "Match the docking window";
            detail = "Use Q/E for height, arrows to level, Space to brake.";
        }
        label(std::string(title), task.x + 60, task.y + 11, 20, palette::text);
        label(std::string(detail), task.x + 60, task.y + 37, 14, muted);
    }

    Session session_;
    SceneRenderer renderer_;
    FlightAudio audio_;
    Screen screen_{Screen::menu};
    FreeCamera freeCamera_;
    Overlays overlays_;
    Algorithm explorerAlgorithm_{Algorithm::kdTree};
    SandboxSettings draft_;
    const std::size_t threadLimit_{sandboxThreadLimit()};
    std::string seedText_{"42"}, notice_;
    std::optional<Algorithm> pendingAlgorithm_;
    std::optional<Action> pendingAction_;
    BroadPhaseDebug treeDebug_;
    std::optional<std::uint64_t> treeTick_;
    std::vector<bool> treePath_;
    std::vector<std::size_t> treeNodesAtDepth_;
    std::vector<const KDTreeDebugNode*> treePlanes_;
    std::vector<TreeBody> treeRoles_;
    std::optional<std::size_t> treePendingFocus_;
    std::size_t treeRoot_{}, treeSelection_{}, treeLeftBodies_{}, treeRightBodies_{}, treeLocalBodies_{};
    unsigned treeDepth_{}, treeMaxDepth_{};
    bool treeSliderHeld_{}, threadSliderHeld_{}, treeNeedsFrame_{true};
    Color noticeColor_{cyan};
    float cinema_{}, impactTime_{}, noticeTime_{};
    bool running_{true}, freeView_{}, seedFocused_{}, muted_{}, looking_{}, singleStep_{};
};
}

int runGame(Screen startScreen) {
    SetTraceLogLevel(LOG_WARNING);
    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_WINDOW_HIGHDPI | FLAG_MSAA_4X_HINT);
    InitWindow(1360, 800, "Salvage Belt");
    if (!IsWindowReady()) {
        std::cerr << "Could not open the Salvage Belt window. Run --summary for a windowless simulation tick.\n";
        return 1;
    }
    SetWindowMinSize(1120, 716);
    SetExitKey(KEY_NULL);
    int result = 0;
    try {
        const std::string root = std::string(GetApplicationDirectory()) + "assets/";
        Game game(root, startScreen);
        if (!game.ready()) {
            std::cerr << "Could not load the scene assets from " << root << '\n';
            result = 1;
        } else {
            while (game.running() && !WindowShouldClose()) game.frame();
        }
    } catch (const std::exception& error) {
        std::cerr << "Salvage Belt: " << error.what() << '\n';
        result = 1;
    }
    CloseWindow();
    return result;
}

}
