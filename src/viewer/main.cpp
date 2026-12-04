#define NOMINMAX
#include <windows.h>
#define GLFW_INCLUDE_NONE
#include "Camera.h"
#include "FileDialog.h"
#include "MovieRecorder.h"
#include "RtxView.h"
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "viewer_imgui_theme.h"
#include "viewer_imgui_widgets.h"
#include <GL/gl.h>
#include <GLFW/glfw3.h>
#include <ecm_ovstage/EcmOverlay.h>
#include <crowdsim/Crowd.h>
#include <crowdsim/ObstaclePlacement.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <mutex>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;
namespace
{
struct Window
{
    GLFWwindow *handle = nullptr;
    GLuint texture = 0;
    bool imgui = false;
    ~Window()
    {
        if (texture)
            glDeleteTextures(1, &texture);
        if (imgui)
            ImGui_ImplGLFW_Shutdown();
        if (handle)
            glfwDestroyWindow(handle);
        glfwTerminate();
    }
};

struct Input
{
    std::string pending;
    bool open = false, frame = false;
    bool loading = false;
    int dragButton = -1;
};
Input &input(GLFWwindow *window)
{
    return *static_cast<Input *>(glfwGetWindowUserPointer(window));
}

void keyCallback(GLFWwindow *window, int key, int scan, int action, int mods)
{
    ImGui_ImplGLFW_KeyCallback(window, key, scan, action, mods);
    if (action != GLFW_PRESS || input(window).loading)
        return;
    if (key == GLFW_KEY_O && (mods & GLFW_MOD_CONTROL))
        input(window).open = true;
    if (!ImGui::GetIO().WantCaptureKeyboard && key == GLFW_KEY_HOME)
        input(window).frame = true;
}
void dropCallback(GLFWwindow *window, int count, const char **paths)
{
    if (count > 0 && !input(window).loading)
        input(window).pending = paths[0];
}

const char *loadStageLabel(viewer::RtxView::LoadStage stage)
{
    using Stage = viewer::RtxView::LoadStage;
    switch (stage)
    {
    case Stage::Initialize:
        return "Initializing RTX and stage runtime";
    case Stage::ReadUsd:
        return "Reading USD and referenced assets";
    case Stage::ComputeHierarchy:
        return "Computing scene hierarchy";
    case Stage::ReadScene:
        return "Reading scene bounds and cameras";
    case Stage::SetupViewer:
        return "Setting up viewer camera and lighting";
    case Stage::PrepareRenderer:
        return "Preparing geometry, materials and textures";
    case Stage::FirstFrame:
        return "Preparing the first RTX image";
    case Stage::Complete:
        return "Ready";
    }
    return "Loading";
}

// Only the worker touches RtxView until get() joins it. GLFW, ImGui and OpenGL
// stay on the main thread, including during blocking SDK initialization calls.
void withLoadingProgress(
    GLFWwindow *window, const std::string &path,
    const std::function<void(const viewer::RtxView::LoadProgress &, const viewer::RtxView::RenderProgress &)> &work)
{
    using Stage = viewer::RtxView::LoadStage;
    std::atomic<Stage> stage{Stage::Initialize};
    std::mutex detailMutex;
    std::string operationDetail;
    double operationFraction = -1;
    const auto started = std::chrono::steady_clock::now();
    const auto filename = fs::u8path(path).filename().u8string();
    std::error_code ec;
    const auto bytes = fs::file_size(fs::u8path(path), ec);
    auto task = std::async(std::launch::async, [&] {
        auto previous = Stage::Initialize;
        auto phaseStarted = started;
        const auto report = [&](Stage value) {
            const auto now = std::chrono::steady_clock::now();
            std::printf("Model loading: %s finished in %.3f s (total %.3f s)\n", loadStageLabel(previous),
                        std::chrono::duration<double>(now - phaseStarted).count(),
                        std::chrono::duration<double>(now - started).count());
            stage.store(value);
            std::printf("Model loading: %s\n", loadStageLabel(value));
            std::fflush(stdout);
            previous = value;
            phaseStarted = now;
        };
        work(report, [&](double fraction, const std::string &detail) {
            std::lock_guard<std::mutex> lock(detailMutex);
            operationDetail = detail;
            operationFraction = fraction;
        });
        report(Stage::Complete);
    });
    do
    {
        glfwPollEvents();
        int fw = 0, fh = 0, ww = 0, wh = 0;
        glfwGetFramebufferSize(window, &fw, &fh);
        glfwGetWindowSize(window, &ww, &wh);
        if (fw <= 0 || fh <= 0 || ww <= 0 || wh <= 0)
            continue;
        ImGui_ImplGLFW_NewFrame();
        const auto phase = stage.load();
        const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
        ImGui::SetNextWindowPos(ImVec2(ww * 0.5f, wh * 0.5f), 0, ImVec2(0.5f, 0.5f));
        ImGui::SetNextWindowSize(ImVec2(std::min(float(ww) - 32, viewer::imgui_theme::ui(540)), 0));
        ImGui::Begin("Loading model", nullptr,
                     ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                         ImGuiWindowFlags_AlwaysAutoResize);
        ImGui::TextWrapped("%s", filename.c_str());
        if (!ec)
            ImGui::Text("%.1f MB", double(bytes) / (1024 * 1024));
        ImGui::Spacing();
        ImGui::TextWrapped("%s", loadStageLabel(phase));
        char label[64];
        std::snprintf(label, sizeof(label), "%d / %d stages complete", int(phase), int(Stage::Complete));
        ImGui::ProgressBar(float(phase) / float(Stage::Complete), ImVec2(-1, 0), label);
        if (phase == Stage::FirstFrame)
        {
            std::string detail;
            double fraction;
            {
                std::lock_guard<std::mutex> lock(detailMutex);
                detail = operationDetail;
                fraction = operationFraction;
            }
            ImGui::TextWrapped("USD imported. Waiting for RTX to prepare textures, materials and the first image.");
            if (!detail.empty())
            {
                ImGui::TextWrapped("%s", detail.c_str());
                if (fraction >= 0)
                    ImGui::ProgressBar(float(std::clamp(fraction, 0.0, 1.0)), ImVec2(-1, 0));
            }
        }
        const char *dots[] = {"", ".", "..", "..."};
        ImGui::Text("Elapsed: %.0f s%s", elapsed, dots[int(std::fmod(elapsed * 2, 4))]);
        ImGui::TextWrapped("Progress tracks loading stages. Large models and first-use shader compilation "
                           "can take several minutes.");
        if (glfwWindowShouldClose(window))
            ImGui::TextWrapped("Closing when the current SDK operation finishes...");
        ImGui::End();
        glViewport(0, 0, fw, fh);
        glClearColor(0.075f, 0.075f, 0.085f, 1);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui::Render();
        ImGui_ImplGLFW_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
    } while (task.wait_for(std::chrono::milliseconds(16)) != std::future_status::ready);
    // Propagate SDK errors only after the worker has stopped using the renderer.
    task.get();
}

void drawImage(GLuint texture, const viewer::RtxView &rtx)
{
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, texture);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, rtx.width(), rtx.height(), 0, GL_RGBA, GL_UNSIGNED_BYTE,
                 rtx.pixels().data());
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glColor4f(1, 1, 1, 1);
    glBegin(GL_QUADS);
    glTexCoord2f(0, 1);
    glVertex2f(-1, -1);
    glTexCoord2f(1, 1);
    glVertex2f(1, -1);
    glTexCoord2f(1, 0);
    glVertex2f(1, 1);
    glTexCoord2f(0, 0);
    glVertex2f(-1, 1);
    glEnd();
    glBindTexture(GL_TEXTURE_2D, 0);
    glDisable(GL_TEXTURE_2D);
}

// Runs `work` on a worker thread while the main thread keeps painting a small status window.
// Only the worker touches the renderer until it finishes; its exception is rethrown here.
using Status = std::function<void(const std::string &)>;
void withBusyDialog(GLFWwindow *window, const char *title, const std::function<void(const Status &)> &work)
{
    std::mutex mutex;
    std::string status = "Starting";
    const auto started = std::chrono::steady_clock::now();
    auto task = std::async(std::launch::async, [&] {
        work([&](const std::string &text) {
            std::printf("%s\n", text.c_str());
            std::lock_guard<std::mutex> lock(mutex);
            status = text;
        });
    });
    do
    {
        glfwPollEvents();
        int fw = 0, fh = 0, ww = 0, wh = 0;
        glfwGetFramebufferSize(window, &fw, &fh);
        glfwGetWindowSize(window, &ww, &wh);
        if (fw <= 0 || fh <= 0 || ww <= 0 || wh <= 0)
            continue;
        ImGui_ImplGLFW_NewFrame();
        ImGui::SetNextWindowPos(ImVec2(ww * 0.5f, wh * 0.5f), 0, ImVec2(0.5f, 0.5f));
        ImGui::SetNextWindowSize(ImVec2(std::min(float(ww) - 32, viewer::imgui_theme::ui(420)), 0));
        ImGui::Begin(title, nullptr,
                     ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                         ImGuiWindowFlags_AlwaysAutoResize);
        {
            std::lock_guard<std::mutex> lock(mutex);
            ImGui::TextWrapped("%s", status.c_str());
        }
        const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
        ImGui::Text("Elapsed: %.1f s", elapsed);
        ImGui::End();
        glViewport(0, 0, fw, fh);
        glClearColor(0.075f, 0.075f, 0.085f, 1);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui::Render();
        ImGui_ImplGLFW_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
    } while (task.wait_for(std::chrono::milliseconds(16)) != std::future_status::ready);
    task.get();
}

// 32-bit top-down BMP of an RGBA image.
void writeBmp(const fs::path &path, const std::vector<uint8_t> &rgba, int width, int height)
{
    std::ofstream file(path, std::ios::binary);
    if (!file)
        throw std::runtime_error("Could not open " + path.u8string());
    const auto put = [&](uint32_t value, int bytes) {
        for (int i = 0; i < bytes; ++i)
            file.put(char((value >> (8 * i)) & 0xff));
    };
    const uint32_t imageSize = uint32_t(width) * height * 4;
    file.put('B');
    file.put('M');
    put(54 + imageSize, 4);
    put(0, 4);
    put(54, 4);
    put(40, 4);
    put(uint32_t(width), 4);
    put(uint32_t(-height), 4); // negative: rows are stored top to bottom
    put(1, 2);
    put(32, 2);
    put(0, 4);
    put(imageSize, 4);
    put(2835, 4);
    put(2835, 4);
    put(0, 4);
    put(0, 4);
    for (std::size_t i = 0; i + 3 < rgba.size(); i += 4)
    {
        file.put(char(rgba[i + 2]));
        file.put(char(rgba[i + 1]));
        file.put(char(rgba[i]));
        file.put(char(uint8_t(255)));
    }
    if (!file)
        throw std::runtime_error("Could not write " + path.u8string());
}

struct Options
{
    std::string scene;
    bool createEcm = false, topView = false, actor = false, crowd = false;
    float lineWidth = 0; // meters; 0 keeps the default
    fs::path screenshot; // written after the scene (and ECM) are shown, then the viewer exits
    int profileFrames = 0;
    int actorCount = 0;
    int obstacleCount = 0, obstaclesPerUpdate = 1;
    float obstacleInterval = 1;
    bool moveObstacles = false;
    fs::path movie;
    int movieFrames = 0;
};

std::vector<crowdsim::CrowdActor> obstacleActors(const crowdsim::Crowd *crowd)
{
    if(!crowd)return {};
    auto actors=crowd->actors();
    for(const auto &actor:crowd->actors())
    {
        auto visible=actor;
        visible.state.ground.position=crowd->renderPosition(actor.id);
        actors.push_back(visible);
    }
    return actors;
}
struct ObstacleStressTimings
{
    std::size_t updates=0,moved=0,lastMoved=0;
    double placement=0,navigation=0,crowd=0,display=0,overlay=0,path=0,total=0,maximum=0;
};

int run(const Options &options)
{
    Window window;
    glfwSetErrorCallback([](int code, const char *message) { std::fprintf(stderr, "GLFW %d: %s\n", code, message); });
    if (!glfwInit())
        throw std::runtime_error("Could not initialize GLFW.");
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 2);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
    window.handle = glfwCreateWindow(1600, 1000, "crowdSim | USD Viewer", nullptr, nullptr);
    if (!window.handle)
        throw std::runtime_error("Could not create the viewer window.");
    glfwSetWindowSizeLimits(window.handle, 640, 480, GLFW_DONT_CARE, GLFW_DONT_CARE);
    glfwMakeContextCurrent(window.handle);
    glfwSwapInterval(1);
    window.imgui = ImGui_ImplGLFW_Init(window.handle, false);
    if (!window.imgui)
        throw std::runtime_error("Could not initialize ImGui.");
    ImGui::GetIO().IniFilename = nullptr;
    viewer::imgui_theme::init_ui_scale();
    viewer::imgui_theme::apply_kit_dark_style();
    viewer::imgui_theme::load_ui_font(window.handle);
    glGenTextures(1, &window.texture);
    Input actions;
    glfwSetWindowUserPointer(window.handle, &actions);
    glfwSetKeyCallback(window.handle, keyCallback);
    glfwSetCharCallback(window.handle, ImGui_ImplGLFW_CharCallback);
    glfwSetMouseButtonCallback(window.handle, ImGui_ImplGLFW_MouseButtonCallback);
    glfwSetScrollCallback(window.handle, ImGui_ImplGLFW_ScrollCallback);
    glfwSetDropCallback(window.handle, dropCallback);

    actions.pending = options.scene;
    std::string error;
    viewer::RtxView rtx;
    viewer::Camera camera;
    camera.init();
    viewer::Vec3 orbitCenter;
    bool presentLoadedFrame = false;

    // Explicit corridor map.
    ecm::BuildSettings ecmSettings;
    std::optional<ecm::Map> ecmMap;
    std::optional<ecm::Path> ecmPath;
    ecm::Vec3 pathStart{}, pathGoal{};
    double pathSpacing = 0.1;
    bool smoothPath = true;
    int pathSmoothingMethod = 0, pathAveragingIterations = 20;
    double pathAveragingSpacing = 0.25, pathAveragingRelaxation = 1.8;
    double pathWallClearance = 0.3, pathTurnRadius = 0.75;
    bool computePath = false, showPath = true, pathEndpointsInitialized = false;
    std::string pathInfo, pickInfo;
    bool pickStartNext = true;
    std::unique_ptr<ecm::MapCache> ecmCache;
    ecm::MapCache::Future pendingEcm;
    ecm::MapCache::Result navigationMap;
    std::unique_ptr<crowdsim::Crowd> simulation;
    double crowdMetersPerUnit = 1;
    int actorCount = options.actorCount > 0 ? options.actorCount : (options.actor && !options.crowd ? 1 : 100);
    bool spawnActor = false;
    int obstacleCount = options.obstacleCount>0?options.obstacleCount:10;
    bool autoAddObstacles=options.obstacleCount>0;
    bool addObstacles = false;
    std::vector<ecm::Obstacle> obstacles;
    std::string obstacleInfo;
    bool moveObstacles=false;
    int obstaclesPerUpdate=options.obstaclesPerUpdate;
    float obstacleInterval=options.obstacleInterval;
    double nextObstacleMove=0;
    ecm::MapCache::Result obstacleBaseMap;
    std::unique_ptr<crowdsim::BoxObstacleMotion> obstacleMotion;
    ObstacleStressTimings obstacleTimings;
    bool measureObstacleOverlay=false,measureObstaclePath=false;
    std::deque<double> recentFrameTimes;
    double lastSimulationMs=0,lastPlanningMs=0;
    bool autoSpawnActor = options.actor;
    std::vector<double> areaWeights;
    ecm_ovstage::EcmDisplay ecmDisplay;
    if (options.lineWidth > 0)
        ecmDisplay.lineWidth = options.lineWidth;
    std::string ecmInfo;
    bool createEcm = options.createEcm, clearEcm = false, updateOverlay = false;
    bool showAreaMeshes = false, updateAreaMarkers = false;
    int screenshotFrames = 0;
    double fpsStarted = glfwGetTime();
    int fpsFrames = 0;
    int profiledFrames = 0;
    int profileReadyFrames = 0;
    double profileStarted = 0;
    double simulationMs = 0, actorsMs = 0, renderMs = 0, presentationMs = 0, frameMs = 0;
    MovieRecorder recorder;
    std::string recordingStatus;
    bool discardLiveDelta = false, autoRecord = !options.movie.empty();
    const auto stopRecording = [&] {
        if (!recorder.active()) return;
        const auto path = recorder.path();
        const auto frames = recorder.frames();
        recorder.stop();
        recordingStatus = "Saved " + fs::u8path(path).filename().u8string();
        discardLiveDelta = true;
        std::printf("Movie saved: %s (%zu frames)\n", path.c_str(), frames);
    };
    while (!glfwWindowShouldClose(window.handle))
    {
        const double frameStarted = options.profileFrames > 0 ? glfwGetTime() : 0;
        glfwPollEvents();
        int fw = 0, fh = 0, ww = 0, wh = 0;
        glfwGetFramebufferSize(window.handle, &fw, &fh);
        glfwGetWindowSize(window.handle, &ww, &wh);
        if (fw <= 0 || fh <= 0 || ww <= 0 || wh <= 0)
        {
            glfwWaitEventsTimeout(0.05);
            fpsStarted = glfwGetTime();
            fpsFrames = 0;
            continue;
        }
        ImGui_ImplGLFW_NewFrame();
        auto &io = ImGui::GetIO();
        bool skipSimulationDelta = discardLiveDelta;
        discardLiveDelta = false;
        if(rtx.loaded()&&!skipSimulationDelta)
        {
            recentFrameTimes.push_back(1000*io.DeltaTime);
            if(recentFrameTimes.size()>120)recentFrameTimes.pop_front();
        }
        const bool profileReady = options.profileFrames > 0 && rtx.loaded() && actions.pending.empty() &&
            !createEcm && !pendingEcm.valid() && !autoSpawnActor && !autoAddObstacles && (!options.actor || simulation);
        if (profileReady) ++profileReadyFrames;
        const bool profile = profileReady && profileReadyFrames > 30;
        if (profile && profiledFrames == 0) profileStarted = frameStarted;
        if (profile && profiledFrames == 0 && simulation)
        {
            const auto &warmup = simulation->timings();
            std::printf("Startup profile: warmup route planning %.2f ms, %zu paths across %zu ticks\n",
                warmup.planning, warmup.paths, warmup.steps);
            simulation->setProfiling(true);
        }
        const float panel = std::max(240.0f, viewer::imgui_theme::ui(300));
        const int left = static_cast<int>(panel * fw / ww);
        const int rw = std::max(1, fw - left), rh = fh;
        const auto startRecording = [&](const std::string &path) {
            recorder.start(path, rw, rh, 30, false);
            presentLoadedFrame = false;
            recordingStatus.clear();
            skipSimulationDelta = discardLiveDelta = true;
        };
        if (recorder.active() && (rw != recorder.width() || rh != recorder.height()))
        {
            try { stopRecording(); }
            catch (const std::exception &e) { error = e.what(); }
            skipSimulationDelta = discardLiveDelta = true;
        }
        if (profile && profiledFrames == 0)
            std::printf("Profile configuration: window %dx%d, RTX image %dx%d, 30 warmup frames\n", ww, wh, rw, rh);
        const auto frameStage = [&] {
            orbitCenter = rtx.center();
            camera.frame(orbitCenter, rtx.radius(), rtx.zUp(), float(rw) / rh);
        };
        const auto topView = [&] {
            frameStage();
            const float distance = (camera.pos - orbitCenter).magnitude();
            camera.look_at(orbitCenter + camera.orbitUp * distance, orbitCenter);
        };
        ImGui::SetNextWindowPos(ImVec2(0, 0));
        ImGui::SetNextWindowSize(ImVec2(panel, float(wh)));
        ImGui::Begin("Scene", nullptr,
                     ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
                         ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings);
        viewer::imgui_widgets::section_heading("USD VIEWER");
        if (viewer::imgui_widgets::button_full_width("Open..."))
            actions.open = true;
        ImGui::TextWrapped("Ctrl+O, or drop a USD file into this window.");
        if (rtx.loaded())
        {
            ImGui::Separator();
            viewer::imgui_widgets::section_heading("Scene");
            ImGui::TextWrapped("%s", fs::u8path(rtx.path()).filename().u8string().c_str());
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("%s", rtx.path().c_str());
            if (viewer::imgui_widgets::button_full_width("Frame stage"))
                actions.frame = true;
            if (viewer::imgui_widgets::button_full_width("Top view"))
                topView();
            if (rtx.initialCamera() && viewer::imgui_widgets::button_full_width("Restore USD camera"))
            {
                frameStage();
                const float speed = camera.speed;
                camera = *rtx.initialCamera();
                camera.speed = speed;
                camera.orbitUp = rtx.zUp() ? viewer::Vec3{0, 0, 1} : viewer::Vec3{0, 1, 0};
            }

            if (viewer::imgui_widgets::button_full_width(recorder.active() ? "Stop recording" : "Record movie"))
            {
                try
                {
                    if (recorder.active()) stopRecording();
                    else
                    {
                        const auto path = selectMovieFile(window.handle);
                        if (!path.empty()) startRecording(path);
                    }
                }
                catch (const std::exception &e) { error = e.what(); }
                skipSimulationDelta = discardLiveDelta = true;
            }
            if (recorder.active())
                ImGui::Text("Recording: %.1f s (30 FPS)", double(recorder.frames()) / recorder.fps());
            else if (!recordingStatus.empty())
                ImGui::TextWrapped("%s", recordingStatus.c_str());

            ImGui::Separator();
            viewer::imgui_widgets::section_heading("Explicit corridor map");
            ImGui::PushItemWidth(ImGui::GetContentRegionAvail().x * 0.45f);
            const auto parameter = [](const char *label, double &value, float step, int precision) {
                float v = float(value);
                if (!ImGui::InputFloat(label, &v, step, step * 5, precision))
                    return false;
                value = v;
                return true;
            };
            if (parameter("Actor radius (m)", ecmSettings.actorRadius, 0.05f, 2) && ecmMap)
            {
                // The map itself is radius independent; only the display of narrow parts changes.
                ecmMap->settings.actorRadius = ecmSettings.actorRadius;
                computePath = true;
                updateOverlay = true;
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Corridors narrower than this are drawn red or hidden. Applies immediately.");
            bool changedFloor = parameter("Actor height (m)", ecmSettings.actorHeight, 0.1f, 2);
            changedFloor |= parameter("Max slope (deg)", ecmSettings.maxSlopeDegrees, 1, 1);
            changedFloor |= parameter("Max step (m)", ecmSettings.maxStepHeight, 0.05f, 2);
            if (ImGui::CollapsingHeader("Advanced"))
            {
                changedFloor |= parameter("Cell size (m)", ecmSettings.cellSize, 0.01f, 3);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Voxel size of the floor analysis. Smaller is more accurate and slower.");
            }
            ImGui::PopItemWidth();
            if (changedFloor && ecmCache)
                createEcm = true;
            if (viewer::imgui_widgets::button_full_width("Create ECM"))
                createEcm = true;
            if (ecmCache)
            {
                const auto &numbers = ecmCache->scene().areaNumbers();
                bool changed = false;
                for (std::size_t i = 0; i < numbers.size(); ++i)
                {
                    bool allowed = areaWeights[i] != -1;
                    const auto label = "Area " + std::to_string(numbers[i]) + " allowed";
                    if (ImGui::Checkbox(label.c_str(), &allowed))
                    {
                        areaWeights[i] = allowed ? 1 : -1;
                        changed = true;
                    }
                }
                if (changed && !createEcm)
                {
                    pendingEcm = ecmCache->request(areaWeights);
                    ecmMap.reset();
                    ecmPath.reset();
                    updateOverlay = true;
                }
                if (pendingEcm.valid())
                    ImGui::TextWrapped("Building area ECM in background...");
                ImGui::Text("ECM variants: %zu", ecmCache->size());
                ImGui::TextWrapped("Shift + left click terrain: set %s", pickStartNext ? "start" : "goal");
                if (!pickInfo.empty())
                    ImGui::TextWrapped("%s", pickInfo.c_str());
                if (!numbers.empty())
                    updateAreaMarkers |= ImGui::Checkbox("Show area meshes", &showAreaMeshes);
                if (!ecmMap && viewer::imgui_widgets::button_full_width("Clear ECM"))
                    clearEcm = true;
            }
            if (ecmMap)
            {
                ImGui::TextWrapped("%s", ecmInfo.c_str());
                updateOverlay |= ImGui::Checkbox("Medial axis", &ecmDisplay.medialAxis);
                updateOverlay |= ImGui::Checkbox("Color by clearance", &ecmDisplay.clearanceColors);
                updateOverlay |= ImGui::Checkbox("Show narrower than actor", &ecmDisplay.narrow);
                updateOverlay |= ImGui::Checkbox("Closest-point spokes", &ecmDisplay.spokes);
                updateOverlay |= ImGui::Checkbox("Free-space boundary", &ecmDisplay.boundary);
                ImGui::PushItemWidth(ImGui::GetContentRegionAvail().x * 0.45f);
                if (ImGui::InputFloat("Line width (m)", &ecmDisplay.lineWidth, 0.01f, 0.05f, 2,
                                      ImGuiInputTextFlags_EnterReturnsTrue))
                {
                    ecmDisplay.lineWidth = std::clamp(ecmDisplay.lineWidth, 0.001f, 10.0f);
                    updateOverlay = true;
                }
                ImGui::PopItemWidth();
                if (ecmDisplay.clearanceColors)
                    ImGui::TextDisabled("Clearance: red < radius, yellow > green > cyan > blue (8x radius)");
                if (ecmDisplay.spokes)
                    ImGui::TextDisabled("Spokes: orange left, purple right");
                if (ImGui::CollapsingHeader("Path A to B"))
                {
                    const auto location = [](const char *label, ecm::Vec3 &point) {
                        float xyz[] = {float(point.x), float(point.y), float(point.z)};
                        if (!ImGui::InputFloat3(label, xyz, 3))
                            return false;
                        point = {xyz[0], xyz[1], xyz[2]};
                        return true;
                    };
                    computePath |= location("Start (world)", pathStart);
                    computePath |= location("Goal (world)", pathGoal);
                    computePath |= parameter("Path spacing (m)", pathSpacing, 0.05f, 3);
                    computePath |= ImGui::Checkbox("Smooth path", &smoothPath);
                    if (smoothPath)
                    {
                        computePath |= parameter("Extra wall clearance (m)", pathWallClearance, 0.05f, 3);
                        computePath |= ImGui::Combo("Smoothing method", &pathSmoothingMethod,
                            "Corridor shortcuts\0Neighbor averaging\0");
                        if (pathSmoothingMethod == 0)
                            computePath |= parameter("Corner trim (m)", pathTurnRadius, 0.05f, 3);
                        else
                        {
                            computePath |= parameter("Averaging spacing (m)", pathAveragingSpacing, 0.05f, 3);
                            computePath |= parameter("Relaxation", pathAveragingRelaxation, 0.1f, 2);
                            if (ImGui::InputInt("Averaging iterations", &pathAveragingIterations))
                            {
                                pathAveragingIterations = std::clamp(pathAveragingIterations, 0, 10000);
                                computePath = true;
                            }
                        }
                    }
                    if (viewer::imgui_widgets::button_full_width("Find path"))
                        computePath = true;
                    updateOverlay |= ImGui::Checkbox("Show path", &showPath);
                    ImGui::TextWrapped("%s", pathInfo.c_str());
                    ImGui::TextWrapped(smoothPath ? "Green: smoothed path."
                        : "Green: A to A'. Yellow: medial axis. Red: B' to B.");
                }
                if (ImGui::CollapsingHeader("Actor simulation"))
                {
                    ImGui::InputInt("Actor count", &actorCount, 1, 100);
                    actorCount = std::clamp(actorCount, 1, 1000);
                    if (viewer::imgui_widgets::button_full_width("Spawn actors")) spawnActor = true;
                    ImGui::InputInt("Obstacle count", &obstacleCount, 1, 10);
                    obstacleCount = std::clamp(obstacleCount, 1, 1000);
                    if (viewer::imgui_widgets::button_full_width("Add obstacles")) addObstacles = true;
                    ImGui::TextWrapped("Boxes: 0.5-1.5 m per side.");
                    if (!obstacleInfo.empty()) ImGui::TextWrapped("%s", obstacleInfo.c_str());
                    if(ImGui::Checkbox("Move obstacles",&moveObstacles))
                    {
                        nextObstacleMove=glfwGetTime()+obstacleInterval;
                        measureObstacleOverlay=measureObstaclePath=false;
                        if(moveObstacles)
                        {
                            obstacleTimings={};recentFrameTimes.clear();
                            if(simulation)simulation->setProfiling(true);
                        }
                    }
                    bool motionSettings=ImGui::InputInt("Obstacles per update",&obstaclesPerUpdate,1,10);
                    obstaclesPerUpdate=std::clamp(obstaclesPerUpdate,1,1000);
                    motionSettings|=ImGui::InputFloat("Update interval (s)",&obstacleInterval,.1f,1.0f,2);
                    if(!std::isfinite(obstacleInterval))obstacleInterval=1.0f;
                    obstacleInterval=std::clamp(obstacleInterval,.1f,60.0f);
                    if(motionSettings)nextObstacleMove=glfwGetTime()+obstacleInterval;
                    ImGui::TextWrapped("Boxes jump up to 1 m per update while actors run.");
                    if(moveObstacles&&(!simulation||obstacles.empty()))ImGui::TextWrapped("Spawn actors and add boxes to start.");
                    if(moveObstacles||obstacleTimings.updates)
                    {
                        double sum=0,maximum=0;
                        for(const auto ms:recentFrameTimes){sum+=ms;maximum=std::max(maximum,ms);}
                        const double average=recentFrameTimes.empty()?0:sum/recentFrameTimes.size();
                        ImGui::Text("Frame avg/max: %.1f / %.1f ms",average,maximum);
                        ImGui::TextWrapped("Simulation: %.1f ms; planning: %.1f ms",lastSimulationMs,lastPlanningMs);
                        ImGui::Text("Moves: %zu; last batch: %zu",obstacleTimings.moved,obstacleTimings.lastMoved);
                        ImGui::Text("Update last/max: %.1f / %.1f ms",obstacleTimings.total,obstacleTimings.maximum);
                        ImGui::TextWrapped("Place %.1f; map %.1f; crowd %.1f ms",obstacleTimings.placement,obstacleTimings.navigation,obstacleTimings.crowd);
                        ImGui::TextWrapped("Boxes %.1f; overlay %.1f; path %.1f ms",obstacleTimings.display,obstacleTimings.overlay,obstacleTimings.path);
                    }
                }
                if (viewer::imgui_widgets::button_full_width("Clear ECM"))
                    clearEcm = true;
            }
        }
        const bool loadingShown = !actions.pending.empty();
        if (loadingShown)
            ImGui::TextWrapped("Loading stage... First use may take a few minutes while shaders compile.");
        if (!error.empty())
        {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1, 0.5f, 0.4f, 1));
            ImGui::TextWrapped("%s", error.c_str());
            ImGui::PopStyleColor();
            if (ImGui::Button("Dismiss"))
                error.clear();
        }
        ImGui::Spacing();
        ImGui::Separator();
        viewer::imgui_widgets::section_heading("Navigation");
        ImGui::TextWrapped("Left drag: orbit\nRight drag: look\nMiddle drag: pan\nWheel: dolly / zoom\nW A S D: "
                           "move\nQ / E: down / up\nShift: move faster\nShift + click: set path start / goal\nHome: frame stage");
        ImGui::End();
        if (actions.frame && rtx.loaded())
            frameStage();
        actions.frame = false;

        if (rtx.loaded())
        {
            // Mouse positions are window coordinates; the renderer uses framebuffer
            // pixels and excludes the left panel. Match its aspect on high-DPI displays.
            const double mouseX = io.MousePos.x * double(fw) / ww;
            const double mouseY = io.MousePos.y * double(fh) / wh;
            const bool inViewport = mouseX >= left && mouseX < fw && mouseY >= 0 && mouseY < fh;
            const bool shiftPick = !io.WantCaptureMouse && inViewport && io.KeyShift && ImGui::IsMouseClicked(0);
            if (shiftPick)
            {
                actions.dragButton = -1;
                if (ecmCache)
                {
                    const auto ray = camera.ray(float(2 * (mouseX - left) / rw - 1),
                                                float(1 - 2 * mouseY / rh), float(rw) / rh);
                    ecm::Vec3 hit;
                    const bool found = ecm::raycastFloor(ecmCache->scene(),
                        {ray.origin.x, ray.origin.y, ray.origin.z},
                        {ray.direction.x, ray.direction.y, ray.direction.z}, hit);
                    const viewer::Vec3 delta{float(hit.x) - camera.pos.x, float(hit.y) - camera.pos.y,
                                              float(hit.z) - camera.pos.z};
                    const float depth = delta.dot(camera.forward);
                    if (found && depth >= camera.nearClip && depth <= camera.farClip)
                    {
                        (pickStartNext ? pathStart : pathGoal) = hit;
                        pickInfo = pickStartNext ? "Start picked" : "Goal picked";
                        std::printf("%s: (%.6f, %.6f, %.6f)\n", pickInfo.c_str(), hit.x, hit.y, hit.z);
                        pickStartNext = !pickStartNext;
                        pathEndpointsInitialized = true;
                        showPath = true;
                        computePath = true;
                        updateOverlay = true;
                    }
                    else
                        pickInfo = "No terrain hit; next endpoint unchanged.";
                }
                else
                    error = "Create the ECM first to pick path endpoints on its terrain.";
            }
            if (!shiftPick && actions.dragButton < 0 && !io.WantCaptureMouse && inViewport)
                for (int button = 0; button < 3; ++button)
                    if (ImGui::IsMouseClicked(button))
                        actions.dragButton = button;
            if (actions.dragButton >= 0)
            {
                const int button = actions.dragButton;
                if (!ImGui::IsMouseDown(button))
                    actions.dragButton = -1;
                else if (button == 0)
                    camera.orbit(io.MouseDelta.x, io.MouseDelta.y, orbitCenter);
                else if (button == 1)
                    camera.look(io.MouseDelta.x, io.MouseDelta.y);
                else
                {
                    const auto previous = camera.pos;
                    const float scale = camera.orthographic ? camera.orthographicHeight / rh
                                                            : (camera.pos - orbitCenter).magnitude() * 0.001f;
                    camera.pan(io.MouseDelta.x, io.MouseDelta.y, scale);
                    orbitCenter += camera.pos - previous;
                }
            }
            if (!io.WantCaptureMouse)
                camera.zoom(io.MouseWheel * 3);
            if (!io.WantCaptureKeyboard && glfwGetWindowAttrib(window.handle, GLFW_FOCUSED))
            {
                const auto down = [&](int key) { return glfwGetKey(window.handle, key) == GLFW_PRESS ? 1.0f : 0.0f; };
                const float speed = camera.speed * std::min(io.DeltaTime, 0.1f) * 15 * (io.KeyShift ? 4 : 1);
                const auto move = (camera.forward * (down(GLFW_KEY_W) - down(GLFW_KEY_S)) +
                                   camera.right * (down(GLFW_KEY_D) - down(GLFW_KEY_A)) +
                                   camera.orbitUp * (down(GLFW_KEY_E) - down(GLFW_KEY_Q))) *
                                  speed;
                camera.pos += move;
                orbitCenter += move;
            }
        }
        // Actors own their permission profiles. Editing the preview route or building another
        // permission variant keeps them alive; replacing physical preparation invalidates them.
        if (recorder.active() && (actions.open || !actions.pending.empty() || createEcm || clearEcm))
        {
            try { stopRecording(); }
            catch (const std::exception &e) { error = e.what(); }
            skipSimulationDelta = discardLiveDelta = true;
        }
        if (createEcm || clearEcm || !actions.pending.empty())
        {
            simulation.reset();
        }
        if (rtx.loaded() && actions.pending.empty())
        {
            if (autoRecord && !createEcm && !pendingEcm.valid() && !autoSpawnActor && !spawnActor &&
                !presentLoadedFrame && (!options.actor || simulation))
            {
                autoRecord = false;
                startRecording(options.movie.u8string());
            }
            if (simulation)
            {
                const double started = glfwGetTime();
                const double planningBefore=simulation->timings().planning;
                const double elapsed = recorder.active() ? (recorder.frames() ? 1.0 / recorder.fps() : 0) :
                    (skipSimulationDelta ? 0 : io.DeltaTime);
                simulation->advance(elapsed);
                const double advanced = glfwGetTime();
                lastSimulationMs=(advanced-started)*1000;
                lastPlanningMs=simulation->timings().planning-planningBefore;
                std::vector<viewer::ActorInstance> instances;
                for (const auto &actor : simulation->actors())
                    instances.push_back({actor.id, simulation->renderPosition(actor.id), actor.settings.radius,
                                         actor.settings.height, actor.state.status == crowdsim::ActorStatus::Arrived});
                rtx.setActors(instances, crowdMetersPerUnit);
                if (profileReadyFrames == 1)
                    std::printf("Startup profile: actor-stage setup %.2f ms\n", (glfwGetTime() - advanced) * 1000);
                if (profile)
                {
                    simulationMs += (advanced - started) * 1000;
                    actorsMs += (glfwGetTime() - advanced) * 1000;
                }
            }
            else
                rtx.setActor(nullptr);
            const double renderStarted = profile ? glfwGetTime() : 0;
            // Present the image produced by the loading worker before asking
            // RTX for another frame, which can itself wait on deferred assets.
            if (presentLoadedFrame)
                presentLoadedFrame = false;
            else
                rtx.render(camera, rw, rh);
            if (profile) renderMs += (glfwGetTime() - renderStarted) * 1000;
            // Let the path tracer converge for a moment before capturing.
            if (!options.screenshot.empty() && !createEcm && !pendingEcm.valid() && ++screenshotFrames == 60)
            {
                writeBmp(options.screenshot, rtx.pixels(), rtx.width(), rtx.height());
                std::printf("Screenshot written: %s\n", options.screenshot.u8string().c_str());
                glfwSetWindowShouldClose(window.handle, GLFW_TRUE);
            }
        }
        if (recorder.active())
        {
            try
            {
                recorder.write(rtx.pixels().data(), rtx.pixels().size());
                if (options.movieFrames > 0 && recorder.frames() >= std::size_t(options.movieFrames))
                {
                    stopRecording();
                    glfwSetWindowShouldClose(window.handle, GLFW_TRUE);
                }
            }
            catch (const std::exception &e)
            {
                error = e.what();
                try { recorder.stop(); }
                catch (const std::exception &stop) { error += std::string("\n") + stop.what(); }
                skipSimulationDelta = discardLiveDelta = true;
                if (!options.movie.empty()) throw std::runtime_error(error);
            }
        }
        const double presentationStarted = profile ? glfwGetTime() : 0;
        glViewport(0, 0, fw, fh);
        glClearColor(0.075f, 0.075f, 0.085f, 1);
        glClear(GL_COLOR_BUFFER_BIT);
        glViewport(left, 0, rw, rh);
        if (!rtx.pixels().empty())
            drawImage(window.texture, rtx);
        glViewport(0, 0, fw, fh);
        ImGui::Render();
        ImGui_ImplGLFW_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window.handle);
        if (profile)
        {
            presentationMs += (glfwGetTime() - presentationStarted) * 1000;
            frameMs = (glfwGetTime() - profileStarted) * 1000;
            if (++profiledFrames % 10 == 0 || profiledFrames == options.profileFrames)
            {
                std::printf("Frame profile: %d frames, %.2f FPS, %.2f ms/frame (simulation %.2f, actors %.2f, RTX %.2f, presentation %.2f ms)\n",
                    profiledFrames, 1000 * profiledFrames / frameMs, frameMs / profiledFrames,
                    simulationMs / profiledFrames, actorsMs / profiledFrames, renderMs / profiledFrames, presentationMs / profiledFrames);
                if (simulation)
                {
                    const auto &t = simulation->timings();
                    const auto arrived = std::count_if(simulation->actors().begin(), simulation->actors().end(),
                        [](const auto &a) { return a.state.status == crowdsim::ActorStatus::Arrived; });
                    std::printf("Simulation profile: %zu ticks, %zu paths (%zu failed), %zu arrived; ms/frame (planning %.4f, neighbors %.4f, steering %.4f, separation %.4f, safety %.4f, update %.4f)\n",
                        t.steps, t.paths, t.pathFailures, std::size_t(arrived), t.planning / profiledFrames, t.neighbors / profiledFrames,
                        t.steering / profiledFrames, t.separation / profiledFrames, t.safety / profiledFrames, t.update / profiledFrames);
                }
            }
            if (profiledFrames >= options.profileFrames) glfwSetWindowShouldClose(window.handle, GLFW_TRUE);
        }
        ++fpsFrames;
        const double now = glfwGetTime();
        if (now - fpsStarted >= 0.5)
        {
            char fps[32];
            std::snprintf(fps, sizeof(fps), " | %.1f FPS", fpsFrames / (now - fpsStarted));
            const auto title = "crowdSim | " +
                (rtx.loaded() ? fs::u8path(rtx.path()).filename().u8string() : "USD Viewer") + fps;
            glfwSetWindowTitle(window.handle, title.c_str());
            fpsStarted = now;
            fpsFrames = 0;
        }

        if (actions.open)
        {
            actions.open = false;
            try
            {
                const auto selected = selectUsdFile(window.handle);
                if (!selected.empty())
                    actions.pending = selected;
            }
            catch (const std::exception &e)
            {
                error = e.what();
            }
        }
        if (createEcm && rtx.loaded() && actions.pending.empty())
        {
            createEcm = false;
            actions.loading = true;
            actions.dragButton = -1;
            try
            {
                std::unique_ptr<ecm::MapCache> preparedCache;
                withBusyDialog(window.handle, "Creating ECM", [&](const Status &status) {
                    status("Extracting scene triangles...");
                    const double extractionStarted = options.profileFrames > 0 ? glfwGetTime() : 0;
                    auto triangles = rtx.extractTriangles();
                    if (options.profileFrames > 0)
                        std::printf("Startup profile: triangle extraction %.2f ms\n", (glfwGetTime() - extractionStarted) * 1000);
                    std::printf("Area markers: %zu meshes\n", triangles.areas.size());
                    for (const auto &area : triangles.areas)
                        std::printf("  areaNr = %d\n", area.number);
                    std::printf("Stage geometry: %zu meshes, %zu shapes, %zu instances, %zu hidden, %zu triangles, "
                                "%s-up, %g m/unit\n",
                                triangles.meshes, triangles.primitives, triangles.instances, triangles.hidden,
                                triangles.mesh.indices.size() / 3, triangles.zUp ? "Z" : "Y",
                                triangles.metersPerUnit);
                    auto settings = ecmSettings;
                    settings.up = triangles.zUp ? ecm::UpAxis::Z : ecm::UpAxis::Y;
                    settings.metersPerUnit = triangles.metersPerUnit;
                    const double preparationStarted = options.profileFrames > 0 ? glfwGetTime() : 0;
                    status("Building the corridor map from " + std::to_string(triangles.mesh.indices.size() / 3) +
                           " triangles...");
                    preparedCache = std::make_unique<ecm::MapCache>(ecm::prepare(triangles.mesh, settings, triangles.areas));
                    if (options.profileFrames > 0)
                        std::printf("Startup profile: physical preparation %.2f ms\n", (glfwGetTime() - preparationStarted) * 1000);
                });
                if (!ecmCache || ecmCache->scene().areaNumbers() != preparedCache->scene().areaNumbers())
                    areaWeights.assign(preparedCache->scene().areaNumbers().size(), 1);
                pendingEcm = {};
                rtx.setObstacles({});
                obstacles.clear();
                obstacleInfo.clear();
                obstacleBaseMap.reset();obstacleMotion.reset();moveObstacles=false;
                measureObstacleOverlay=measureObstaclePath=false;obstacleTimings={};
                navigationMap.reset();
                ecmCache = std::move(preparedCache);
                ecmMap.reset();
                ecmPath.reset();
                pendingEcm = ecmCache->request(areaWeights);
                rtx.setOverlay("");
                rtx.setAreaMarkersVisible(showAreaMeshes);
                error.clear();
            }
            catch (const std::exception &e)
            {
                error = e.what();
                std::fprintf(stderr, "Create ECM: %s\n", error.c_str());
            }
            actions.loading = false;
            updateOverlay = false;
        }
        if (!clearEcm && pendingEcm.valid() && pendingEcm.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
        {
            try
            {
                auto readyMap = pendingEcm.get();
                const auto readyBase=readyMap;
                if (!obstacles.empty())
                {
                    actions.loading = true;
                    try
                    {
                        withBusyDialog(window.handle, "Updating obstacles", [&](const Status &status) {
                            status("Updating routes around existing boxes...");
                            readyMap = std::make_shared<const ecm::Map>(ecm::updateObstacles(*readyMap, obstacles));
                        });
                    }
                    catch (...) { actions.loading = false; throw; }
                    actions.loading = false;
                    discardLiveDelta = true;
                }
                navigationMap = std::move(readyMap);
                obstacleBaseMap=readyBase;obstacleMotion.reset();
                ecmMap = *navigationMap; // keep display changes separate from immutable cached maps
                ecmMap->settings.actorRadius = ecmSettings.actorRadius;
                if (autoSpawnActor)
                {
                    spawnActor = true;
                    autoSpawnActor = false;
                }
                if (!pathEndpointsInitialized && !ecmMap->empty())
                {
                    const ecm::Sample *first = nullptr, *last = nullptr;
                    for (const auto &edge : ecmMap->edges)
                        for (const auto &sample : edge.samples)
                            if (!first || sample.clearance > first->clearance)
                                first = &sample;
                    double farthest = -1;
                    for (const auto &edge : ecmMap->edges)
                        for (const auto &sample : edge.samples)
                        {
                            const auto delta = ecm::Vec3{sample.position.x - first->position.x,
                                sample.position.y - first->position.y, sample.position.z - first->position.z};
                            const double distance = delta.x * delta.x + delta.y * delta.y + delta.z * delta.z;
                            if (sample.clearance >= ecmSettings.actorRadius * 1.5 && distance > farthest)
                            {
                                last = &sample;
                                farthest = distance;
                            }
                        }
                    const auto offAxis = [](const ecm::Sample &sample) {
                        return ecm::Vec3{sample.position.x + (sample.left.x - sample.position.x) * 0.2,
                            sample.position.y + (sample.left.y - sample.position.y) * 0.2,
                            sample.position.z + (sample.left.z - sample.position.z) * 0.2};
                    };
                    if (first)
                    {
                        pathStart = offAxis(*first);
                        pathGoal = offAxis(last ? *last : *first);
                        pathEndpointsInitialized = true;
                    }
                }
                computePath = true;
                const auto &s = ecmMap->stats;
                const auto &prep = ecmCache->scene().stats();
                char text[512];
                std::snprintf(text, sizeof(text),
                    "%zu vertices, %zu edges\n%d x %d cells of %.3f m, %zu walkable surfaces\n"
                    "%zu layers, %zu surface links between layers\n"
                    "%zu boundary loops, %zu segments\n"
                    "Prepare: voxels %.0f ms, floor %.0f ms, areas %.0f ms\n"
                    "Variant: mask %.1f ms, outline %.1f ms, Voronoi %.1f ms, graph %.1f ms",
                    ecmMap->vertices.size(), ecmMap->edges.size(), s.gridWidth, s.gridHeight, s.cellSize,
                    s.walkableCells, s.layerCount, s.portalCount, s.boundaryLoops, s.boundarySegments, prep.rasterizeMs, prep.floorMs,
                    prep.areaRasterizeMs, s.maskMs, s.contourMs, s.voronoiMs, s.graphMs);
                ecmInfo = text;
                std::printf("ECM: %s\n", ecmInfo.c_str());
                updateOverlay = true;
                error.clear();
            }
            catch (const std::exception &e)
            {
                error = e.what();
            }
            pendingEcm = {};
        }
        if (computePath && ecmMap && !clearEcm)
        {
            const double pathStarted=glfwGetTime();
            computePath = false;
            ecmPath.reset();
            try
            {
                ecm::Path path;
                ecm::PathSettings settings;
                settings.sampleSpacing = pathSpacing;
                settings.actorRadius = ecmSettings.actorRadius;
                settings.smooth = smoothPath;
                settings.wallClearance = pathWallClearance;
                settings.turnRadius = pathTurnRadius;
                settings.smoothingMethod = pathSmoothingMethod == 0 ? ecm::SmoothingMethod::Corridor
                    : ecm::SmoothingMethod::NeighborAverage;
                settings.averagingSpacing = pathAveragingSpacing;
                settings.averagingRelaxation = pathAveragingRelaxation;
                settings.averagingIterations = std::size_t(pathAveragingIterations);
                const auto queryStart = std::chrono::steady_clock::now();
                if (ecm::findPath(*ecmMap, pathStart, pathGoal, path, settings))
                {
                    char info[128];
                    const double queryMs = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - queryStart).count();
                    std::snprintf(info, sizeof(info), "%.2f m, %zu samples, %.2f ms", path.length, path.points.size(), queryMs);
                    pathInfo = info;
                    ecmPath = std::move(path);
                    std::printf("Path: %s\n", pathInfo.c_str());
                }
                else
                    pathInfo = "No route: endpoints must be in reachable free space with actor clearance.";
            }
            catch (const std::exception &e)
            {
                pathInfo = e.what();
            }
            updateOverlay = true;
            if(measureObstaclePath)
            {
                obstacleTimings.path=(glfwGetTime()-pathStarted)*1000;
                obstacleTimings.total+=obstacleTimings.path;
                obstacleTimings.maximum=std::max(obstacleTimings.maximum,obstacleTimings.total);
                measureObstaclePath=false;
                measureObstacleOverlay=true;nextObstacleMove=INFINITY;
            }
        }
        if (spawnActor)
        {
            spawnActor = false;
            if (navigationMap && !clearEcm)
                try
                {
                    crowdsim::ActorSettings settings;
                    settings.radius = ecmSettings.actorRadius;
                    settings.height = navigationMap->settings.actorHeight;
                    auto batch = std::make_unique<crowdsim::Crowd>();
                    if (options.profileFrames > 0||moveObstacles) batch->setProfiling(true);
                    std::random_device random;
                    const uint64_t seed = options.profileFrames > 0 ? 42 : (uint64_t(random()) << 32) ^ uint64_t(random());
                    const auto requested = std::size_t(std::clamp(actorCount, 1, 1000));
                    const double spawnStarted = options.profileFrames > 0 ? glfwGetTime() : 0;
                    const auto placed = batch->addRandom(navigationMap, requested, settings, seed);
                    if (options.profileFrames > 0)
                        std::printf("Startup profile: spawning %zu actors %.2f ms\n", placed, (glfwGetTime() - spawnStarted) * 1000);
                    batch->setPaused(false);
                    simulation = std::move(batch);
                    crowdMetersPerUnit = navigationMap->settings.metersPerUnit;
                    error = placed == requested ? "" : "Spawned " + std::to_string(placed) + " of " +
                        std::to_string(requested) + " actors. Fewer separated start/goal positions could be found; try a smaller count.";
                }
                catch (const std::exception &e)
                {
                    error = e.what();
                }
        }
        const bool autoObstacleBatch=autoAddObstacles&&navigationMap&&ecmMap&&!pendingEcm.valid()&&
            (!options.actor||simulation)&&!clearEcm;
        if(autoObstacleBatch){addObstacles=true;autoAddObstacles=false;}
        if (addObstacles)
        {
            addObstacles = false;
            if (navigationMap && ecmMap && !clearEcm && !pendingEcm.valid())
                try
                {
                    const auto requested = std::size_t(std::clamp(obstacleCount, 1, 1000));
                    const auto protectedActors=obstacleActors(simulation.get());
                    std::random_device random;
                    const uint64_t seed = options.profileFrames>0?42:(uint64_t(random()) << 32) ^ uint64_t(random());
                    auto combined = obstacles;
                    std::shared_ptr<const ecm::Map> nextMap;
                    std::optional<ecm::Map> nextDisplay;
                    std::size_t added = 0;
                    actions.loading = true;
                    withBusyDialog(window.handle, "Adding obstacles", [&](const Status &status) {
                        status("Finding free floor for boxes...");
                        auto boxes = crowdsim::placeRandomBoxObstacles(*navigationMap, protectedActors, obstacles, requested, seed);
                        added = boxes.size();
                        if (!added) return;
                        combined.insert(combined.end(), boxes.begin(), boxes.end());
                        status("Updating routes around boxes...");
                        nextMap = std::make_shared<const ecm::Map>(ecm::updateObstacles(*navigationMap, combined));
                        nextDisplay = *nextMap;
                        nextDisplay->settings.actorRadius = ecmSettings.actorRadius;
                        status("Adding boxes to the scene...");
                        rtx.setObstacles(combined);
                        try { if (simulation) simulation->setObstacles(combined); }
                        catch (...) { rtx.setObstacles(obstacles); throw; }
                    });
                    actions.loading = false;
                    if (added)
                    {
                        navigationMap = std::move(nextMap);
                        ecmMap = std::move(nextDisplay);
                        obstacles.swap(combined);
                        ecmPath.reset();
                        pathInfo = "Recomputing route around boxes...";
                        computePath = updateOverlay = true;
                    }
                    obstacleInfo = "Added " + std::to_string(added) + " of " + std::to_string(requested) +
                        " boxes (" + std::to_string(obstacles.size()) + " total).";
                    if (added < requested) obstacleInfo += " Not enough free, flat floor for the rest.";
                    std::printf("Obstacles: %s\n",obstacleInfo.c_str());
                    if(autoObstacleBatch&&options.moveObstacles)
                    {
                        moveObstacles=true;nextObstacleMove=glfwGetTime()+obstacleInterval;
                        if(simulation)simulation->setProfiling(true);
                    }
                    error.clear();
                }
                catch (const std::exception &e)
                {
                    actions.loading = false;
                    error = e.what();
                }
            discardLiveDelta = true;
        }
        const bool canMoveObstacles=moveObstacles&&simulation&&!simulation->paused()&&!obstacles.empty()&&
            navigationMap&&obstacleBaseMap&&ecmMap&&!clearEcm&&!createEcm&&!pendingEcm.valid()&&actions.pending.empty();
        if(!canMoveObstacles)nextObstacleMove=glfwGetTime()+obstacleInterval;
        else if(!measureObstaclePath&&!discardLiveDelta&&glfwGetTime()>=nextObstacleMove)
        {
            const double started=glfwGetTime();
            try
            {
                if(!obstacleMotion)obstacleMotion=std::make_unique<crowdsim::BoxObstacleMotion>(*obstacleBaseMap,42);
                auto batch=obstacleMotion->propose(obstacleActors(simulation.get()),obstacles,std::size_t(obstaclesPerUpdate));
                const double placed=glfwGetTime();
                obstacleTimings.lastMoved=batch.moved;
                obstacleTimings.placement=(placed-started)*1000;
                obstacleTimings.navigation=obstacleTimings.crowd=obstacleTimings.display=0;
                obstacleTimings.overlay=obstacleTimings.path=0;
                if(batch.moved)
                {
                    auto nextMap=std::make_shared<const ecm::Map>(ecm::updateObstacles(*navigationMap,batch.obstacles));
                    auto nextDisplay=*nextMap;nextDisplay.settings.actorRadius=ecmSettings.actorRadius;
                    const double rebuilt=glfwGetTime();
                    obstacleTimings.navigation=(rebuilt-placed)*1000;
                    rtx.setObstacles(batch.obstacles);
                    const double displayed=glfwGetTime();
                    obstacleTimings.display=(displayed-rebuilt)*1000;
                    try { simulation->setObstacles(batch.obstacles); }
                    catch (...) { rtx.setObstacles(obstacles);throw; }
                    obstacleTimings.crowd=(glfwGetTime()-displayed)*1000;
                    navigationMap=std::move(nextMap);ecmMap=std::move(nextDisplay);
                    obstacles.swap(batch.obstacles);
                    ecmPath.reset();computePath=updateOverlay=true;
                    measureObstacleOverlay=measureObstaclePath=true;
                    ++obstacleTimings.updates;obstacleTimings.moved+=batch.moved;
                    // Include preview/overlay work below and next frame in the reported cost.
                    nextObstacleMove=INFINITY;
                }
                else nextObstacleMove=glfwGetTime()+obstacleInterval;
                obstacleTimings.total=(glfwGetTime()-started)*1000;
                obstacleTimings.maximum=std::max(obstacleTimings.maximum,obstacleTimings.total);
            }
            catch(const std::exception &e)
            {
                moveObstacles=false;measureObstacleOverlay=measureObstaclePath=false;
                error=std::string("Obstacle motion stopped: ")+e.what();
                std::fprintf(stderr,"%s\n",error.c_str());
            }
        }
        if ((clearEcm || updateOverlay) && rtx.loaded())
        {
            const double overlayStarted=glfwGetTime();
            const bool removeObstacles = clearEcm;
            if (clearEcm)
            {
                pendingEcm = {};
                ecmMap.reset();
                ecmPath.reset();
                pathEndpointsInitialized = false;
                pickStartNext = true;
                pickInfo.clear();
                ecmCache.reset();
                navigationMap.reset();
                obstacles.clear();
                obstacleInfo.clear();
                obstacleBaseMap.reset();obstacleMotion.reset();moveObstacles=false;
                measureObstacleOverlay=measureObstaclePath=false;obstacleTimings={};
                areaWeights.clear();
            }
            clearEcm = updateOverlay = false;
            try
            {
                if (removeObstacles) rtx.setObstacles({});
                const ecm_ovstage::PathEndpoints endpoints{pathStart, pathGoal};
                rtx.setOverlay(ecmMap ? ecm_ovstage::ecmOverlayLayer(*ecmMap, ecmDisplay, rtx.overlayRoot(),
                    showPath && ecmPath ? &*ecmPath : nullptr,
                    showPath && pathEndpointsInitialized ? &endpoints : nullptr) : "");
                rtx.setAreaMarkersVisible(showAreaMeshes || !ecmCache);
            }
            catch (const std::exception &e)
            {
                error = e.what();
            }
            if(measureObstacleOverlay)
            {
                const double elapsed=(glfwGetTime()-overlayStarted)*1000;
                obstacleTimings.overlay+=elapsed;obstacleTimings.total+=elapsed;
                obstacleTimings.maximum=std::max(obstacleTimings.maximum,obstacleTimings.total);
                measureObstacleOverlay=false;
                if(!measureObstaclePath)
                {
                    nextObstacleMove=glfwGetTime()+obstacleInterval;
                    std::printf("Obstacle update: %zu moved; %.2f ms total (place %.2f, map %.2f, crowd %.2f, boxes %.2f, overlay %.2f, path %.2f)\n",
                        obstacleTimings.lastMoved,obstacleTimings.total,obstacleTimings.placement,obstacleTimings.navigation,
                        obstacleTimings.crowd,obstacleTimings.display,obstacleTimings.overlay,obstacleTimings.path);
                }
            }
        }
        if (updateAreaMarkers && rtx.loaded())
        {
            updateAreaMarkers = false;
            try
            {
                rtx.setAreaMarkersVisible(showAreaMeshes || !ecmCache);
            }
            catch (const std::exception &e)
            {
                error = e.what();
            }
        }
        // Keep pumping and painting the window while the SDK loads the model.
        if (loadingShown && !actions.pending.empty())
        {
            const auto requested = fs::absolute(fs::u8path(actions.pending)).u8string();
            actions.pending.clear();
            glfwSetWindowTitle(window.handle, "crowdSim | Loading USD...");
            actions.loading = true;
            actions.dragButton = -1;
            try
            {
                withLoadingProgress(window.handle, requested,
                                    [&](const viewer::RtxView::LoadProgress &progress,
                                        const viewer::RtxView::RenderProgress &renderProgress) {
                                        rtx.initialize();
                                        rtx.load(requested, rw, rh, progress);
                                        frameStage();
                                        progress(viewer::RtxView::LoadStage::FirstFrame);
                                        rtx.render(camera, rw, rh, renderProgress);
                                    });
                presentLoadedFrame = true;
                // Discard pending results and prepared data belonging to the previous stage.
                simulation.reset();
                obstacles.clear();
                obstacleInfo.clear();
                obstacleBaseMap.reset();obstacleMotion.reset();moveObstacles=false;
                measureObstacleOverlay=measureObstaclePath=false;obstacleTimings={};
                navigationMap.reset();
                pendingEcm = {};
                ecmCache.reset();
                areaWeights.clear();
                ecmMap.reset();
                ecmPath.reset();
                pathEndpointsInitialized = false;
                pickStartNext = true;
                pickInfo.clear();
                computePath = false;
                showAreaMeshes = false;
                updateAreaMarkers = false;
                if (options.topView)
                    topView();
                error.clear();
                std::printf("First image ready: %s\n", requested.c_str());
            }
            catch (const std::exception &e)
            {
                error = e.what();
                std::fprintf(stderr, "%s\n", error.c_str());
            }
            actions.loading = false;
            if (glfwWindowShouldClose(window.handle))
                break;
            const auto title =
                "crowdSim | " + (rtx.loaded() ? fs::u8path(rtx.path()).filename().u8string() : "USD Viewer");
            glfwSetWindowTitle(window.handle, title.c_str());
            fpsStarted = glfwGetTime();
            fpsFrames = 0;
        }
    }
    stopRecording();
    return 0;
}
} // namespace

int wmain(int argc, wchar_t **argv)
{
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    try
    {
        Options options;
        for (int i = 1; i < argc; ++i)
        {
            const std::wstring arg = argv[i];
            if (arg == L"--ecm")
                options.createEcm = true;
            else if (arg == L"--actor")
            {
                options.actor = true;
                options.createEcm = true;
            }
            else if (arg == L"--crowd")
            {
                options.crowd = options.actor = options.createEcm = true;
            }
            else if (arg == L"--actors" && i + 1 < argc)
            {
                options.actorCount = std::stoi(argv[++i]);
                if (options.actorCount < 1 || options.actorCount > 1000)
                    throw std::invalid_argument("Actor count must be 1..1000.");
                options.crowd = options.actor = options.createEcm = true;
            }
            else if(arg==L"--obstacles"&&i+1<argc)
            {
                options.obstacleCount=std::stoi(argv[++i]);
                if(options.obstacleCount<1||options.obstacleCount>1000)throw std::invalid_argument("Obstacle count must be 1..1000.");
                options.createEcm=true;
            }
            else if(arg==L"--move-obstacles")options.moveObstacles=true;
            else if(arg==L"--obstacles-per-update"&&i+1<argc)
            {
                options.obstaclesPerUpdate=std::stoi(argv[++i]);
                if(options.obstaclesPerUpdate<1||options.obstaclesPerUpdate>1000)throw std::invalid_argument("Obstacles per update must be 1..1000.");
            }
            else if(arg==L"--obstacle-interval"&&i+1<argc)
            {
                options.obstacleInterval=std::stof(argv[++i]);
                if(!std::isfinite(options.obstacleInterval)||options.obstacleInterval<.1f||options.obstacleInterval>60)
                    throw std::invalid_argument("Obstacle interval must be 0.1..60 seconds.");
            }
            else if (arg == L"--top")
                options.topView = true;
            else if (arg == L"--line-width" && i + 1 < argc)
                options.lineWidth = std::stof(argv[++i]);
            else if (arg == L"--screenshot" && i + 1 < argc)
                options.screenshot = fs::absolute(argv[++i]);
            else if (arg == L"--record" && i + 1 < argc)
                options.movie = fs::absolute(argv[++i]);
            else if (arg == L"--record-frames" && i + 1 < argc)
            {
                options.movieFrames = std::stoi(argv[++i]);
                if (options.movieFrames < 1) throw std::invalid_argument("Movie frame count must be positive.");
            }
            else if (arg == L"--profile-frames" && i + 1 < argc)
            {
                options.profileFrames = std::stoi(argv[++i]);
                if (options.profileFrames < 1) throw std::invalid_argument("Profile frame count must be positive.");
            }
            else if (arg == L"--help" || arg == L"-h")
            {
                std::puts("Usage: crowdSim_viewer [scene.usd] [--ecm] [--actor|--crowd] [--top] [--screenshot image.bmp]\n"
                          "  --ecm         create the corridor map once the scene is loaded\n"
                          "  --actor       create ECM and start one actor with random endpoints\n"
                          "  --crowd       create ECM and start 100 actors with random endpoints\n"
                          "  --actors N    create ECM and start N actors (1..1000)\n"
                          "  --obstacles N add N random boxes after ECM/actor setup (1..1000)\n"
                          "  --move-obstacles continuously relocate boxes while actors run\n"
                          "  --obstacles-per-update N  boxes visited per interval (default 1)\n"
                          "  --obstacle-interval S     idle seconds between updates (default 1)\n"
                          "  --top         look straight down at the scene\n"
                          "  --profile-frames N  print frame timings and exit after N frames (actor seed 42)\n"
                          "  --record FILE      record the rendered view to a 30 FPS MP4\n"
                          "  --record-frames N  finish the movie after N frames, then exit\n"
                          "  --screenshot  save the rendered view after it settles, then exit");
                return 0;
            }
            else if (!arg.empty() && arg[0] != L'-')
                options.scene = fs::absolute(fs::path(arg)).u8string();
            else
                throw std::runtime_error("Unknown argument. Run with --help.");
        }
        if (options.movieFrames > 0 && options.movie.empty())
            throw std::invalid_argument("--record-frames requires --record output.mp4.");
        if(options.moveObstacles&&(options.obstacleCount==0||!options.actor))
            throw std::invalid_argument("--move-obstacles requires --obstacles N and --actor/--crowd/--actors N.");
        return run(options);
    }
    catch (const std::exception &e)
    {
        std::fprintf(stderr, "crowdSim viewer: %s\n", e.what());
        return 1;
    }
}
