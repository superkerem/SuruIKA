#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <limits>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include <webots/Display.hpp>
#include <webots/Field.hpp>
#include <webots/Gyro.hpp>
#include <webots/InertialUnit.hpp>
#include <webots/Lidar.hpp>
#include <webots/Motor.hpp>
#include <webots/Node.hpp>
#include <webots/PositionSensor.hpp>
#include <webots/Supervisor.hpp>

using namespace webots;

// --- MAP AND ROBOT PARAMETERS ---
constexpr int GRID_SIZE = 180;             // 180x180 cells (18m x 18m local map, covers full arena)
constexpr double RESOLUTION = 0.10;        // 0.10m per cell for narrow maze corridors
constexpr double ORIGIN_OFFSET = (GRID_SIZE * RESOLUTION) / 2.0;

// Relative target coordinates from start pose (0.0, 0.0) in meters
// From spawn (-3.5, -3.5), relative (6.5, 6.5) maps to world (3.0, 3.0)
constexpr double RELATIVE_GOAL_X = 6.5;
constexpr double RELATIVE_GOAL_Y = 6.5;

// TurtleBot3 Burger physical dimensions
constexpr double WHEEL_RADIUS = 0.033;     // meters
constexpr double AXLE_LENGTH = 0.160;      // meters
constexpr double LIDAR_OFFSET_X = -0.03;   // LiDAR sits 3 cm behind the wheel axle

constexpr double MAX_SPEED = 3.5;          // rad/s
constexpr int INFLATION_RADIUS = 1;        // 1 cell = 0.10m margin (matches 0.09m robot radius)
constexpr int OBSTACLE_HIT_THRESHOLD = 3;  // hits required to confirm an obstacle
constexpr int OBSTACLE_MAX_HITS = 8;       // confidence cap so grazing rays don't flicker walls
constexpr double INF = std::numeric_limits<double>::infinity();

struct Cell {
    int x;
    int y;

    bool operator==(const Cell& other) const { return x == other.x && y == other.y; }
    bool operator!=(const Cell& other) const { return !(*this == other); }
};

struct Key {
    double first;
    double second;

    bool operator<(const Key& other) const {
        if (std::abs(first - other.first) > 1e-9) {
            return first < other.first;
        }
        return second < other.second - 1e-9;
    }

    bool operator!=(const Key& other) const {
        return std::abs(first - other.first) > 1e-9 || std::abs(second - other.second) > 1e-9;
    }
};

struct QueueNode {
    Key key;
    Cell cell;

    bool operator>(const QueueNode& other) const {
        return other.key < key;
    }
};

Cell localToGrid(double x, double y) {
    int gx = static_cast<int>((x + ORIGIN_OFFSET) / RESOLUTION);
    int gy = static_cast<int>((y + ORIGIN_OFFSET) / RESOLUTION);
    gx = std::max(0, std::min(GRID_SIZE - 1, gx));
    gy = std::max(0, std::min(GRID_SIZE - 1, gy));
    return { gx, gy };
}

std::pair<double, double> gridToLocal(Cell cell) {
    double x = (cell.x + 0.5) * RESOLUTION - ORIGIN_OFFSET;
    double y = (cell.y + 0.5) * RESOLUTION - ORIGIN_OFFSET;
    return { x, y };
}

class DStarLite {
public:
    DStarLite(int gridSize, Cell start, Cell goal)
        : gridSize_(gridSize),
        sStart_(start),
        sGoal_(goal),
        sLast_(start),
        kM_(0.0),
        scanStamp_(0),
        g_(gridSize* gridSize, INF),
        rhs_(gridSize* gridSize, INF),
        inflatedObstacles_(gridSize* gridSize, false),
        rawObstacles_(gridSize* gridSize, false),
        hitCounts_(gridSize* gridSize, 0),
        cellStamp_(gridSize* gridSize, 0),
        currentKey_(gridSize* gridSize, { INF, INF }),
        likelihoodField_(gridSize* gridSize, 0.0f) {
        rhs_[toIndex(sGoal_)] = 0.0;
        Key initKey = calculateKey(sGoal_);
        currentKey_[toIndex(sGoal_)] = initKey;
        openList_.push({ initKey, sGoal_ });
    }

    void updateStart(Cell newStart) {
        if (newStart != sStart_) {
            kM_ += heuristic(sLast_, newStart);
            sLast_ = newStart;
            sStart_ = newStart;

            int sIdx = toIndex(sStart_);
            if (inflatedObstacles_[sIdx]) {
                inflatedObstacles_[sIdx] = false;
                updateVertex(sStart_);
                for (const Cell& nb : getNeighbors(sStart_)) {
                    updateVertex(nb);
                }
            }
        }
    }

    bool recoverFromBlockedStart() {
        bool clearedAny = false;
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                int nx = sStart_.x + dx;
                int ny = sStart_.y + dy;
                if (nx < 0 || nx >= gridSize_ || ny < 0 || ny >= gridSize_) continue;
                int idx = ny * gridSize_ + nx;
                // Clear inflation margin around robot while keeping real walls intact
                if (inflatedObstacles_[idx] && !rawObstacles_[idx]) {
                    inflatedObstacles_[idx] = false;
                    clearedAny = true;
                }
            }
        }

        if (clearedAny) {
            kM_ += heuristic(sLast_, sStart_);
            sLast_ = sStart_;
            for (int dx = -2; dx <= 2; ++dx) {
                for (int dy = -2; dy <= 2; ++dy) {
                    int nx = sStart_.x + dx;
                    int ny = sStart_.y + dy;
                    if (nx >= 0 && nx < gridSize_ && ny >= 0 && ny < gridSize_) {
                        updateVertex({ nx, ny });
                    }
                }
            }
            computeShortestPath();
            if (g_[toIndex(sStart_)] != INF) {
                return true;
            }
        }

        // Fallback: erode transient hits by 1 if noisy hits sealed a narrow corridor
        bool decayed = false;
        int totalCells = gridSize_ * gridSize_;
        for (int idx = 0; idx < totalCells; ++idx) {
            if (hitCounts_[idx] > 0) {
                hitCounts_[idx] -= 1;
                if (hitCounts_[idx] < OBSTACLE_HIT_THRESHOLD && rawObstacles_[idx]) {
                    rawObstacles_[idx] = false;
                    decayed = true;
                }
            }
        }
        if (!decayed) {
            return false;
        }

        rebuildLikelihoodField();
        std::fill(inflatedObstacles_.begin(), inflatedObstacles_.end(), false);
        for (int x = 0; x < gridSize_; ++x) {
            for (int y = 0; y < gridSize_; ++y) {
                if (!rawObstacles_[y * gridSize_ + x]) continue;
                for (int dx = -INFLATION_RADIUS; dx <= INFLATION_RADIUS; ++dx) {
                    for (int dy = -INFLATION_RADIUS; dy <= INFLATION_RADIUS; ++dy) {
                        int ix = x + dx, iy = y + dy;
                        if (ix >= 0 && ix < gridSize_ && iy >= 0 && iy < gridSize_) {
                            inflatedObstacles_[iy * gridSize_ + ix] = true;
                        }
                    }
                }
            }
        }
        inflatedObstacles_[toIndex(sStart_)] = false;
        inflatedObstacles_[toIndex(sGoal_)] = false;

        std::fill(g_.begin(), g_.end(), INF);
        std::fill(rhs_.begin(), rhs_.end(), INF);
        std::fill(currentKey_.begin(), currentKey_.end(), Key{ INF, INF });
        while (!openList_.empty()) openList_.pop();

        kM_ = 0.0;
        sLast_ = sStart_;
        rhs_[toIndex(sGoal_)] = 0.0;
        Key initKey = calculateKey(sGoal_);
        currentKey_[toIndex(sGoal_)] = initKey;
        openList_.push({ initKey, sGoal_ });
        computeShortestPath();

        return g_[toIndex(sStart_)] != INF;
    }

    Cell getStart() const { return sStart_; }
    Cell getGoal() const { return sGoal_; }
    bool isRawObstacle(int x, int y) const { return rawObstacles_[y * gridSize_ + x]; }
    bool isInflatedObstacle(int x, int y) const { return inflatedObstacles_[y * gridSize_ + x]; }
    int getHitCount(int x, int y) const { return hitCounts_[y * gridSize_ + x]; }

    // Align current LiDAR hit points (in robot base frame) against existing map walls
    bool matchScanToMap(double& poseX, double& poseY, double& poseYaw,
        const std::vector<std::pair<double, double>>& localHits) const {
        if (confirmedObstacleCount_ < 25 || localHits.size() < 15) {
            return false;
        }

        static constexpr double DX_CANDIDATES[7] = { -0.075, -0.050, -0.025, 0.0, 0.025, 0.050, 0.075 };
        static constexpr double DY_CANDIDATES[7] = { -0.075, -0.050, -0.025, 0.0, 0.025, 0.050, 0.075 };
        static constexpr double DYAW_CANDIDATES[5] = { -0.035, -0.0175, 0.0, 0.0175, 0.035 };

        double bestNetScore = -1e9;
        double bestRawScore = 0.0;
        double bestX = poseX;
        double bestY = poseY;
        double bestYaw = poseYaw;

        const double invCount = 1.0 / static_cast<double>(localHits.size());

        for (double dyaw : DYAW_CANDIDATES) {
            double candYaw = poseYaw + dyaw;
            double c = std::cos(candYaw);
            double s = std::sin(candYaw);
            double rotPenalty = 25.0 * (dyaw * dyaw);

            for (double dx : DX_CANDIDATES) {
                double candX = poseX + dx;
                for (double dy : DY_CANDIDATES) {
                    double candY = poseY + dy;
                    double transPenalty = 12.0 * (dx * dx + dy * dy);

                    double scoreSum = 0.0;
                    for (const auto& pt : localHits) {
                        double wx = candX + pt.first * c - pt.second * s;
                        double wy = candY + pt.first * s + pt.second * c;

                        int gx = static_cast<int>(std::floor((wx + ORIGIN_OFFSET) / RESOLUTION));
                        int gy = static_cast<int>(std::floor((wy + ORIGIN_OFFSET) / RESOLUTION));
                        if (gx >= 0 && gx < gridSize_ && gy >= 0 && gy < gridSize_) {
                            scoreSum += likelihoodField_[gy * gridSize_ + gx];
                        }
                    }

                    double rawScore = scoreSum * invCount;
                    double netScore = rawScore - transPenalty - rotPenalty;

                    if (netScore > bestNetScore) {
                        bestNetScore = netScore;
                        bestRawScore = rawScore;
                        bestX = candX;
                        bestY = candY;
                        bestYaw = candYaw;
                    }
                }
            }
        }

        // Apply pose correction only when sufficient wall overlap exists
        if (bestRawScore > 0.35) {
            poseX = bestX;
            poseY = bestY;
            poseYaw = std::atan2(std::sin(bestYaw), std::cos(bestYaw));
            return true;
        }
        return false;
    }

    // Rebuild smooth 5x5 distance-weighted likelihood field around confirmed walls
    void rebuildLikelihoodField() {
        std::fill(likelihoodField_.begin(), likelihoodField_.end(), 0.0f);
        confirmedObstacleCount_ = 0;

        static constexpr float KERNEL[5][5] = {
            {0.05f, 0.10f, 0.20f, 0.10f, 0.05f},
            {0.10f, 0.40f, 0.65f, 0.40f, 0.10f},
            {0.20f, 0.65f, 1.00f, 0.65f, 0.20f},
            {0.10f, 0.40f, 0.65f, 0.40f, 0.10f},
            {0.05f, 0.10f, 0.20f, 0.10f, 0.05f}
        };

        for (int y = 0; y < gridSize_; ++y) {
            for (int x = 0; x < gridSize_; ++x) {
                if (!rawObstacles_[y * gridSize_ + x]) {
                    continue;
                }
                confirmedObstacleCount_++;

                for (int dy = -2; dy <= 2; ++dy) {
                    int ny = y + dy;
                    if (ny < 0 || ny >= gridSize_) continue;
                    for (int dx = -2; dx <= 2; ++dx) {
                        int nx = x + dx;
                        if (nx < 0 || nx >= gridSize_) continue;
                        int nIdx = ny * gridSize_ + nx;
                        float w = KERNEL[dy + 2][dx + 2];
                        if (w > likelihoodField_[nIdx]) {
                            likelihoodField_[nIdx] = w;
                        }
                    }
                }
            }
        }
    }

    void computeShortestPath() {
        while (!openList_.empty()) {
            QueueNode top = openList_.top();
            int uIdx = toIndex(top.cell);

            if (top.key != currentKey_[uIdx]) {
                openList_.pop();
                continue;
            }

            Key kStart = calculateKey(sStart_);
            if (!(top.key < kStart) && rhs_[toIndex(sStart_)] == g_[toIndex(sStart_)]) {
                break;
            }

            openList_.pop();
            currentKey_[uIdx] = { INF, INF };

            Key kOld = top.key;
            Key kNew = calculateKey(top.cell);

            if (kOld < kNew) {
                currentKey_[uIdx] = kNew;
                openList_.push({ kNew, top.cell });
            }
            else if (g_[uIdx] > rhs_[uIdx]) {
                g_[uIdx] = rhs_[uIdx];
                for (const Cell& nb : getNeighbors(top.cell)) {
                    updateVertex(nb);
                }
            }
            else {
                g_[uIdx] = INF;
                updateVertex(top.cell);
                for (const Cell& nb : getNeighbors(top.cell)) {
                    updateVertex(nb);
                }
            }
        }
    }

    bool updateMapFromLidar(
        const std::vector<Cell>& hitCells,
        const std::vector<Cell>& freeCells,
        int inflationRadius
    ) {
        scanStamp_ += 2;
        int freeStamp = scanStamp_ - 1;
        int hitStamp = scanStamp_;

        for (const Cell& c : freeCells) {
            cellStamp_[toIndex(c)] = freeStamp;
        }
        for (const Cell& c : hitCells) {
            if (c != sStart_ && c != sGoal_) {
                cellStamp_[toIndex(c)] = hitStamp;
            }
        }

        bool rawChanged = false;
        int totalCells = gridSize_ * gridSize_;

        for (int idx = 0; idx < totalCells; ++idx) {
            int stamp = cellStamp_[idx];
            if (stamp == freeStamp) {
                if (hitCounts_[idx] > 0) {
                    hitCounts_[idx] = std::max(0, hitCounts_[idx] - 2);
                    if (hitCounts_[idx] == 0 && rawObstacles_[idx]) {
                        rawObstacles_[idx] = false;
                        rawChanged = true;
                    }
                }
            }
            else if (stamp == hitStamp) {
                if (hitCounts_[idx] < OBSTACLE_MAX_HITS) {
                    hitCounts_[idx]++;
                    if (hitCounts_[idx] >= OBSTACLE_HIT_THRESHOLD && !rawObstacles_[idx]) {
                        rawObstacles_[idx] = true;
                        rawChanged = true;
                    }
                }
            }
        }

        if (!rawChanged) {
            return false;
        }

        rebuildLikelihoodField();

        std::vector<bool> newInflated(totalCells, false);
        for (int x = 0; x < gridSize_; ++x) {
            for (int y = 0; y < gridSize_; ++y) {
                if (!rawObstacles_[y * gridSize_ + x]) continue;
                for (int dx = -inflationRadius; dx <= inflationRadius; ++dx) {
                    for (int dy = -inflationRadius; dy <= inflationRadius; ++dy) {
                        int ix = x + dx;
                        int iy = y + dy;
                        if (ix >= 0 && ix < gridSize_ && iy >= 0 && iy < gridSize_) {
                            newInflated[iy * gridSize_ + ix] = true;
                        }
                    }
                }
            }
        }
        newInflated[toIndex(sStart_)] = false;
        newInflated[toIndex(sGoal_)] = false;

        std::vector<Cell> modifiedCells;
        for (int x = 0; x < gridSize_; ++x) {
            for (int y = 0; y < gridSize_; ++y) {
                int idx = y * gridSize_ + x;
                if (newInflated[idx] != inflatedObstacles_[idx]) {
                    inflatedObstacles_[idx] = newInflated[idx];
                    modifiedCells.push_back({ x, y });
                }
            }
        }

        if (modifiedCells.empty()) {
            return false;
        }

        kM_ += heuristic(sLast_, sStart_);
        sLast_ = sStart_;

        for (const Cell& cell : modifiedCells) {
            updateVertex(cell);
            for (const Cell& nb : getNeighbors(cell)) {
                updateVertex(nb);
            }
        }

        computeShortestPath();
        return true;
    }

    // Erases stale/drifted obstacle ghosts if the robot gets boxed in
    void decayObstacles() {
        int totalCells = gridSize_ * gridSize_;
        bool changed = false;
        for (int idx = 0; idx < totalCells; ++idx) {
            if (hitCounts_[idx] > 0) {
                hitCounts_[idx] = std::max(0, hitCounts_[idx] - 2);
                if (hitCounts_[idx] == 0 && rawObstacles_[idx]) {
                    rawObstacles_[idx] = false;
                    changed = true;
                }
            }
        }
        if (!changed) return;

        rebuildLikelihoodField();

        std::fill(inflatedObstacles_.begin(), inflatedObstacles_.end(), false);
        for (int x = 0; x < gridSize_; ++x) {
            for (int y = 0; y < gridSize_; ++y) {
                if (!rawObstacles_[y * gridSize_ + x]) continue;
                for (int dx = -INFLATION_RADIUS; dx <= INFLATION_RADIUS; ++dx) {
                    for (int dy = -INFLATION_RADIUS; dy <= INFLATION_RADIUS; ++dy) {
                        int ix = x + dx, iy = y + dy;
                        if (ix >= 0 && ix < gridSize_ && iy >= 0 && iy < gridSize_) {
                            inflatedObstacles_[iy * gridSize_ + ix] = true;
                        }
                    }
                }
            }
        }
        inflatedObstacles_[toIndex(sStart_)] = false;
        inflatedObstacles_[toIndex(sGoal_)] = false;

        std::fill(g_.begin(), g_.end(), INF);
        std::fill(rhs_.begin(), rhs_.end(), INF);
        std::fill(currentKey_.begin(), currentKey_.end(), Key{ INF, INF });
        while (!openList_.empty()) openList_.pop();

        kM_ = 0.0;
        sLast_ = sStart_;
        rhs_[toIndex(sGoal_)] = 0.0;
        Key initKey = calculateKey(sGoal_);
        currentKey_[toIndex(sGoal_)] = initKey;
        openList_.push({ initKey, sGoal_ });
        computeShortestPath();
    }

    bool getNextStep(Cell& nextCell, double currentYaw) const {
        if (g_[toIndex(sStart_)] == INF) {
            return false;
        }

        double minCost = INF;
        bool found = false;

        for (const Cell& nb : getNeighbors(sStart_)) {
            double stepAngle = std::atan2(nb.y - sStart_.y, nb.x - sStart_.x);
            double headingDiff = std::abs(std::atan2(std::sin(stepAngle - currentYaw), std::cos(stepAngle - currentYaw)));
            double totalCost = edgeCost(sStart_, nb) + g_[toIndex(nb)] + 0.35 * (headingDiff / 3.14159265);
            if (totalCost < minCost) {
                minCost = totalCost;
                nextCell = nb;
                found = true;
            }
        }
        return found;
    }

    std::vector<Cell> extractFullPath() const {
        std::vector<Cell> path;
        if (g_[toIndex(sStart_)] == INF) {
            return path;
        }

        Cell curr = sStart_;
        path.push_back(curr);
        int maxSteps = gridSize_ * 4;

        while (curr != sGoal_ && maxSteps-- > 0) {
            double minCost = INF;
            Cell bestNext = curr;
            for (const Cell& nb : getNeighbors(curr)) {
                double totalCost = edgeCost(curr, nb) + g_[toIndex(nb)];
                if (totalCost < minCost) {
                    minCost = totalCost;
                    bestNext = nb;
                }
            }
            if (bestNext == curr || minCost == INF) {
                break;
            }
            curr = bestNext;
            path.push_back(curr);
        }
        return path;
    }

    bool isSegmentClear(double x0, double y0, double x1, double y1) const {
        double dist = std::hypot(x1 - x0, y1 - y0);
        int steps = std::max(1, static_cast<int>(dist / (RESOLUTION * 0.5)));
        for (int s = 1; s <= steps; ++s) {
            double t = static_cast<double>(s) / steps;
            Cell c = localToGrid(x0 + t * (x1 - x0), y0 + t * (y1 - y0));
            if (inflatedObstacles_[toIndex(c)] && c != sGoal_) {
                return false;
            }
        }
        return true;
    }

    std::pair<double, double> getLookaheadTarget(double robotX, double robotY, double lookaheadDist) const {
        std::vector<Cell> path = extractFullPath();
        if (path.empty()) {
            return gridToLocal(sGoal_);
        }
        if (path.size() == 1) {
            return gridToLocal(path[0]);
        }

        std::pair<double, double> bestTarget = gridToLocal(path[1]);
        for (size_t i = 1; i < path.size(); ++i) {
            auto [wx, wy] = gridToLocal(path[i]);
            if (!isSegmentClear(robotX, robotY, wx, wy)) {
                break;
            }
            bestTarget = { wx, wy };
            if (std::hypot(wx - robotX, wy - robotY) >= lookaheadDist) {
                break;
            }
        }
        return bestTarget;
    }

private:
    int gridSize_;
    Cell sStart_;
    Cell sGoal_;
    Cell sLast_;
    double kM_;
    int scanStamp_;

    std::vector<double> g_;
    std::vector<double> rhs_;
    std::vector<bool> inflatedObstacles_;
    std::vector<bool> rawObstacles_;
    std::vector<int> hitCounts_;
    std::vector<int> cellStamp_;
    std::vector<Key> currentKey_;
    std::priority_queue<QueueNode, std::vector<QueueNode>, std::greater<QueueNode>> openList_;

    std::vector<float> likelihoodField_;
    int confirmedObstacleCount_ = 0;

    int toIndex(Cell c) const { return c.y * gridSize_ + c.x; }

    double heuristic(Cell a, Cell b) const {
        return std::hypot(a.x - b.x, a.y - b.y);
    }

    Key calculateKey(Cell s) const {
        int idx = toIndex(s);
        double minVal = std::min(g_[idx], rhs_[idx]);
        return { minVal + heuristic(sStart_, s) + kM_, minVal };
    }

    double edgeCost(Cell a, Cell b) const {
        if (inflatedObstacles_[toIndex(b)] && b != sGoal_) {
            return INF;
        }
        if (a.x != b.x && a.y != b.y) {
            if (inflatedObstacles_[toIndex({ b.x, a.y })] ||
                inflatedObstacles_[toIndex({ a.x, b.y })]) {
                return INF;
            }
        }
        return std::hypot(a.x - b.x, a.y - b.y);
    }

    std::vector<Cell> getNeighbors(Cell s) const {
        std::vector<Cell> neighbors;
        neighbors.reserve(8);
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                if (dx == 0 && dy == 0) continue;
                int nx = s.x + dx;
                int ny = s.y + dy;
                if (nx >= 0 && nx < gridSize_ && ny >= 0 && ny < gridSize_) {
                    neighbors.push_back({ nx, ny });
                }
            }
        }
        return neighbors;
    }

    void updateVertex(Cell u) {
        int uIdx = toIndex(u);
        if (u != sGoal_) {
            double minRhs = INF;
            for (const Cell& sPrime : getNeighbors(u)) {
                double c = edgeCost(u, sPrime) + g_[toIndex(sPrime)];
                if (c < minRhs) {
                    minRhs = c;
                }
            }
            rhs_[uIdx] = minRhs;
        }

        if (g_[uIdx] != rhs_[uIdx]) {
            Key k = calculateKey(u);
            currentKey_[uIdx] = k;
            openList_.push({ k, u });
        }
        else {
            currentKey_[uIdx] = { INF, INF };
        }
    }
};

class MapVisualizer2D {
public:
    explicit MapVisualizer2D(Display* display) : display_(display) {
        if (!display_) {
            std::cout << "WARNING: Display device 'map_display' not found! Add a 360x360 Display node to extensionSlot.\n";
            return;
        }
        dispW_ = display_->getWidth();
        dispH_ = display_->getHeight();
        buffer_.resize(dispW_ * dispH_, packBGRA(30, 30, 36));
        if (dispW_ < GRID_SIZE || dispH_ < GRID_SIZE) {
            std::cout << "WARNING: Display size is " << dispW_ << "x" << dispH_
                << ". Set width=360 and height=360 for clear 180x180 grid inspection.\n";
        }
    }

    void update(const DStarLite& planner, Cell robotCell, double robotYaw) {
        if (!display_) return;

        const uint32_t colFree = packBGRA(30, 30, 36);       // Dark background
        const uint32_t colGridLine = packBGRA(46, 46, 56);   // 1-meter grid lines
        const uint32_t colInflated = packBGRA(42, 68, 110);  // Dark blue inflation margin
        const uint32_t colTransient = packBGRA(154, 52, 18); // Orange unconfirmed hits
        const uint32_t colRawObs = packBGRA(239, 68, 68);    // Red confirmed walls
        const uint32_t colPath = packBGRA(6, 182, 212);      // Cyan D* Lite path
        const uint32_t colGoal = packBGRA(34, 197, 94);      // Green goal
        const uint32_t colRobot = packBGRA(250, 204, 21);    // Yellow robot
        const uint32_t colHeading = packBGRA(255, 255, 255); // White heading arrow

        // 1. Draw occupancy grid cells (+X right, +Y up)
        for (int gy = 0; gy < GRID_SIZE; ++gy) {
            int flippedY = GRID_SIZE - 1 - gy;
            int py0 = (flippedY * dispH_) / GRID_SIZE;
            int py1 = std::max(py0 + 1, ((flippedY + 1) * dispH_) / GRID_SIZE);

            for (int gx = 0; gx < GRID_SIZE; ++gx) {
                uint32_t color = colFree;
                if (planner.isRawObstacle(gx, gy)) {
                    color = colRawObs;
                }
                else if (planner.isInflatedObstacle(gx, gy)) {
                    color = colInflated;
                }
                else if (planner.getHitCount(gx, gy) > 0) {
                    color = colTransient;
                }
                else if (gx % 10 == 0 || gy % 10 == 0) {
                    color = colGridLine; // 1.0m reference grid
                }

                int px0 = (gx * dispW_) / GRID_SIZE;
                int px1 = std::max(px0 + 1, ((gx + 1) * dispW_) / GRID_SIZE);
                fillBlock(px0, py0, px1, py1, color);
            }
        }

        // 2. Draw planned D* Lite path
        for (const Cell& c : planner.extractFullPath()) {
            drawCellMarker(c.x, c.y, 0, colPath);
        }

        // 3. Draw goal marker (3x3 cells)
        Cell goal = planner.getGoal();
        drawCellMarker(goal.x, goal.y, 1, colGoal);

        // 4. Draw robot marker (3x3 cells) + heading line
        drawCellMarker(robotCell.x, robotCell.y, 1, colRobot);

        int rCenterX = ((robotCell.x * 2 + 1) * dispW_) / (2 * GRID_SIZE);
        int rCenterY = (((GRID_SIZE - 1 - robotCell.y) * 2 + 1) * dispH_) / (2 * GRID_SIZE);
        int arrowLen = std::max(8, dispW_ / 25);
        for (int step = 0; step <= arrowLen; ++step) {
            int hx = rCenterX + static_cast<int>(std::round(step * std::cos(robotYaw)));
            int hy = rCenterY - static_cast<int>(std::round(step * std::sin(robotYaw)));
            if (hx >= 0 && hx < dispW_ && hy >= 0 && hy < dispH_) {
                buffer_[hy * dispW_ + hx] = colHeading;
            }
        }

        // 5. Push entire frame in a single IPC call
        ImageRef* img = display_->imageNew(dispW_, dispH_, buffer_.data(), Display::BGRA);
        display_->imagePaste(img, 0, 0, false);
        display_->imageDelete(img);
    }

private:
    Display* display_ = nullptr;
    int dispW_ = 0;
    int dispH_ = 0;
    std::vector<uint32_t> buffer_;

    static constexpr uint32_t packBGRA(uint8_t r, uint8_t g, uint8_t b, uint8_t a = 255) {
        return (static_cast<uint32_t>(a) << 24) |
            (static_cast<uint32_t>(r) << 16) |
            (static_cast<uint32_t>(g) << 8) |
            static_cast<uint32_t>(b);
    }

    void fillBlock(int x0, int y0, int x1, int y1, uint32_t color) {
        for (int y = y0; y < y1; ++y) {
            uint32_t* row = &buffer_[y * dispW_];
            for (int x = x0; x < x1; ++x) {
                row[x] = color;
            }
        }
    }

    void drawCellMarker(int gx, int gy, int cellPad, uint32_t color) {
        int minGx = std::max(0, gx - cellPad);
        int maxGx = std::min(GRID_SIZE - 1, gx + cellPad);
        int minGy = std::max(0, gy - cellPad);
        int maxGy = std::min(GRID_SIZE - 1, gy + cellPad);

        int px0 = (minGx * dispW_) / GRID_SIZE;
        int px1 = std::max(px0 + 1, ((maxGx + 1) * dispW_) / GRID_SIZE);
        int py0 = ((GRID_SIZE - 1 - maxGy) * dispH_) / GRID_SIZE;
        int py1 = std::max(py0 + 1, ((GRID_SIZE - minGy) * dispH_) / GRID_SIZE);
        fillBlock(px0, py0, px1, py1, color);
    }
};

int main() {
    Supervisor* robot = new Supervisor();
    int timeStep = static_cast<int>(robot->getBasicTimeStep());

    Node* selfNode = robot->getSelf();
    const double* initWorldPos = selfNode->getPosition();
    const double* initRot = selfNode->getField("rotation")->getSFRotation();

    constexpr bool ENABLE_MOTION_LOCKS = true;

    double worldGoalX = initWorldPos[0] + RELATIVE_GOAL_X;
    double worldGoalY = initWorldPos[1] + RELATIVE_GOAL_Y;

    std::cout << "Spawn world: (" << initWorldPos[0] << ", " << initWorldPos[1]
        << ") -> Target world: (" << worldGoalX << ", " << worldGoalY << ")\n";

    if (std::abs(worldGoalX) > 4.8 || std::abs(worldGoalY) > 4.8) {
        std::cout << "WARNING: Target is outside the 10x10m arena walls! Set robot translation to -3.5 -3.5 0.\n";
    }
    if (std::abs(initRot[3]) > 0.05) {
        std::cout << "WARNING: Robot initial rotation is non-zero! Set robot rotation to 0 0 1 0 for aligned odometry.\n";
    }

    Display* display = robot->getDisplay("map_display");
    MapVisualizer2D visualizer2D(display);

    Lidar* lidar = robot->getLidar("LDS-01");
    if (!lidar) {
        lidar = robot->getLidar("lidar");
    }
    lidar->enable(timeStep);
    double lidarFov = lidar->getFov();
    int lidarRes = lidar->getHorizontalResolution();
    double lidarMinRange = lidar->getMinRange();
    double lidarMaxRange = lidar->getMaxRange();

    Motor* leftMotor = robot->getMotor("left wheel motor");
    Motor* rightMotor = robot->getMotor("right wheel motor");
    leftMotor->setPosition(INF);
    rightMotor->setPosition(INF);
    leftMotor->setVelocity(0.0);
    rightMotor->setVelocity(0.0);

    InertialUnit* imu = robot->getInertialUnit("inertial unit");
    Gyro* gyro = robot->getGyro("gyro");
    double initImuYaw = 0.0;

    if (imu) {
        imu->enable(timeStep);
    }
    else if (gyro) {
        gyro->enable(timeStep);
    }

    robot->step(timeStep);
    if (imu) {
        initImuYaw = imu->getRollPitchYaw()[2];
    }

    PositionSensor* leftSensor = robot->getPositionSensor("left wheel sensor");
    PositionSensor* rightSensor = robot->getPositionSensor("right wheel sensor");
    leftSensor->enable(timeStep);
    rightSensor->enable(timeStep);

    robot->step(timeStep);

    double robotX = 0.0;
    double robotY = 0.0;
    double robotYaw = 0.0;
    double prevLeftPos = leftSensor->getValue();
    double prevRightPos = rightSensor->getValue();
    double yawOffset = 0.0;

    Cell startGrid = localToGrid(robotX, robotY);
    Cell goalGrid = localToGrid(RELATIVE_GOAL_X, RELATIVE_GOAL_Y);
    Cell prevGrid = startGrid;

    DStarLite planner(GRID_SIZE, startGrid, goalGrid);
    planner.computeShortestPath();
    visualizer2D.update(planner, startGrid, robotYaw);

    std::vector<Cell> hitCells;
    std::vector<Cell> freeCells;
    hitCells.reserve(lidarRes);
    freeCells.reserve(lidarRes * 50);

    // Debug telemetry output
    std::ofstream debugLog("drift_debug.csv");
    debugLog << "time,imu_ok,yaw_imu_deg,yaw_wheel_deg,ang_speed,lin_speed,wall_mod90_deg,map_updated\n";
    double wheelOnlyYaw = robotYaw;

    int stepCounter = 0;
    double dt = timeStep / 1000.0;
    int turnCooldown = 0;
    int avoidTurnDir = 0;
    while (robot->step(timeStep) != -1) {
        // 1. Read wheel encoders and compute raw odometry increments
        double currLeftPos = leftSensor->getValue();
        double currRightPos = rightSensor->getValue();

        double deltaLeft = (currLeftPos - prevLeftPos) * WHEEL_RADIUS;
        double deltaRight = (currRightPos - prevRightPos) * WHEEL_RADIUS;
        prevLeftPos = currLeftPos;
        prevRightPos = currRightPos;

        double deltaCenter = (deltaLeft + deltaRight) / 2.0;
        double deltaTheta = (deltaRight - deltaLeft) / AXLE_LENGTH;

        double prevYaw = robotYaw;
        double rawImuYaw = 0.0;
        double predictedYaw = robotYaw;
        if (imu) {
            rawImuYaw = imu->getRollPitchYaw()[2] - initImuYaw;
            predictedYaw = std::atan2(std::sin(rawImuYaw + yawOffset), std::cos(rawImuYaw + yawOffset));
        }
        else if (gyro) {
            double gz = gyro->getValues()[2];
            predictedYaw = std::atan2(std::sin(robotYaw + gz * dt), std::cos(robotYaw + gz * dt));
        }
        else {
            predictedYaw = std::atan2(std::sin(robotYaw + deltaTheta), std::cos(robotYaw + deltaTheta));
        }

        double deltaYaw = std::atan2(std::sin(predictedYaw - prevYaw), std::cos(predictedYaw - prevYaw));
        double angularSpeed = std::abs(deltaYaw) / dt;
        double midYaw = std::atan2(std::sin(prevYaw + deltaYaw / 2.0), std::cos(prevYaw + deltaYaw / 2.0));

        // 2. Read LiDAR ranges early for front safety check and local scan-matching points
        const float* ranges = lidar->getRangeImage();
        double minFrontDist = lidarMaxRange;
        double leftClearance = 0.0;
        double rightClearance = 0.0;
        int leftCount = 0;
        int rightCount = 0;

        std::vector<std::pair<double, double>> localHits;
        localHits.reserve(lidarRes / 2);

        for (int i = 0; i < lidarRes; ++i) {
            double dist = ranges[i];
            if (!std::isfinite(dist) || dist < lidarMinRange) {
                continue;
            }

            double rayAngle = (lidarFov / 2.0) - ((i + 0.5) / lidarRes) * lidarFov;

            if (std::abs(rayAngle) < 0.52) {
                minFrontDist = std::min(minFrontDist, dist);
            }
            if (rayAngle > 0.25 && rayAngle < 1.57) {
                leftClearance += std::min(dist, lidarMaxRange);
                leftCount++;
            }
            else if (rayAngle < -0.25 && rayAngle > -1.57) {
                rightClearance += std::min(dist, lidarMaxRange);
                rightCount++;
            }

            if (i % 2 == 0 && dist < lidarMaxRange * 0.95) {
                double lx = LIDAR_OFFSET_X + dist * std::cos(rayAngle);
                double ly = dist * std::sin(rayAngle);
                localHits.emplace_back(lx, ly);
            }
        }

        // 3. Odometry prediction with optional motion locks against slip/wall pushing
        bool isPureTurn = ENABLE_MOTION_LOCKS && (angularSpeed > 0.15) && (std::abs(deltaLeft + deltaRight) < 0.004);
        bool isBlockedFront = ENABLE_MOTION_LOCKS && (minFrontDist < 0.175) && (deltaCenter > 0.0);

        if (!isPureTurn && !isBlockedFront) {
            robotX += deltaCenter * std::cos(midYaw);
            robotY += deltaCenter * std::sin(midYaw);
        }
        robotYaw = predictedYaw;

        // 4. Scan-to-map pose correction (SLAM front-end) before updating grid or map
        if (planner.matchScanToMap(robotX, robotY, robotYaw, localHits)) {
            if (imu) {
                yawOffset = std::atan2(std::sin(robotYaw - rawImuYaw), std::cos(robotYaw - rawImuYaw));
                yawOffset = std::clamp(yawOffset, -0.07, 0.07);
                robotYaw = std::atan2(std::sin(rawImuYaw + yawOffset), std::cos(rawImuYaw + yawOffset));
            }
        }

        // 5. Update planner start cell only when entering a new cell
        Cell currentGrid = localToGrid(robotX, robotY);
        if (currentGrid != prevGrid) {
            planner.updateStart(currentGrid);
            planner.computeShortestPath();
            prevGrid = currentGrid;
        }

        if (currentGrid == planner.getGoal() || std::hypot(RELATIVE_GOAL_X - robotX, RELATIVE_GOAL_Y - robotY) < 0.20) {
            leftMotor->setVelocity(0.0);
            rightMotor->setVelocity(0.0);
            visualizer2D.update(planner, currentGrid, robotYaw);
            std::cout << "Goal reached! Estimated pose: (" << robotX << ", " << robotY << ")\n";
            break;
        }

        // 6. Project LiDAR rays using corrected pose and update occupancy grid
        std::vector<std::pair<double, double>> worldHitPoints;
        worldHitPoints.reserve(lidarRes);
        hitCells.clear();
        freeCells.clear();

        double sensorX = robotX + LIDAR_OFFSET_X * std::cos(robotYaw);
        double sensorY = robotY + LIDAR_OFFSET_X * std::sin(robotYaw);

        for (int i = 0; i < lidarRes; ++i) {
            double dist = ranges[i];
            if (!std::isfinite(dist) || dist < lidarMinRange) {
                continue;
            }

            double rayAngle = (lidarFov / 2.0) - ((i + 0.5) / lidarRes) * lidarFov;
            double worldAngle = robotYaw + rayAngle;
            double cosA = std::cos(worldAngle);
            double sinA = std::sin(worldAngle);

            double maxFreeDist = std::min(dist, lidarMaxRange * 0.95) - (RESOLUTION * 1.6);
            for (double r = RESOLUTION * 0.7; r < maxFreeDist; r += RESOLUTION * 0.7) {
                freeCells.push_back(localToGrid(sensorX + r * cosA, sensorY + r * sinA));
            }

            if (dist < lidarMaxRange * 0.95) {
                double obsX = sensorX + dist * cosA;
                double obsY = sensorY + dist * sinA;
                hitCells.push_back(localToGrid(obsX, obsY));
                worldHitPoints.emplace_back(obsX, obsY);
            }
        }

        if (ENABLE_MOTION_LOCKS) {
            if (angularSpeed > 0.05) {
                turnCooldown = 4;
            }
            else if (turnCooldown > 0) {
                turnCooldown--;
            }
        }
        else {
            turnCooldown = 0;
        }

        bool mapUpdated = false;
        if (turnCooldown == 0 && !isBlockedFront) {
            mapUpdated = planner.updateMapFromLidar(hitCells, freeCells, INFLATION_RADIUS);
            if (mapUpdated) {
                std::cout << "Map updated, D* Lite path recalculated.\n";
            }
        }

        // 7. Debug telemetry logging
        wheelOnlyYaw = std::atan2(std::sin(wheelOnlyYaw + deltaTheta), std::cos(wheelOnlyYaw + deltaTheta));
        double linSpeed = deltaCenter / dt;

        double sinSum = 0.0, cosSum = 0.0;
        for (size_t k = 1; k < worldHitPoints.size(); ++k) {
            double dx = worldHitPoints[k].first - worldHitPoints[k - 1].first;
            double dy = worldHitPoints[k].second - worldHitPoints[k - 1].second;
            double segLen = std::hypot(dx, dy);
            if (segLen > 0.02 && segLen < 0.25) {
                double segAngle = std::atan2(dy, dx);
                sinSum += std::sin(4.0 * segAngle);
                cosSum += std::cos(4.0 * segAngle);
            }
        }
        double wallMod90Deg = (std::atan2(sinSum, cosSum) / 4.0) * 180.0 / M_PI;

        debugLog << robot->getTime() << ","
            << (imu != nullptr ? 1 : 0) << ","
            << (robotYaw * 180.0 / M_PI) << ","
            << (wheelOnlyYaw * 180.0 / M_PI) << ","
            << angularSpeed << ","
            << linSpeed << ","
            << wallMod90Deg << ","
            << (mapUpdated ? 1 : 0) << "\n";

        // 8. Refresh 2D display every 6 steps
        if (++stepCounter % 6 == 0) {
            visualizer2D.update(planner, currentGrid, robotYaw);
        }

        // 9. Reactive close-obstacle guard + line-of-sight lookahead PD steering
        if (minFrontDist < 0.165) {
            leftMotor->setVelocity(-MAX_SPEED * 0.25);
            rightMotor->setVelocity(-MAX_SPEED * 0.25);
        }
        else if (minFrontDist < 0.21) {
            if (avoidTurnDir == 0) {
                double avgLeft = (leftCount > 0) ? (leftClearance / leftCount) : 0.0;
                double avgRight = (rightCount > 0) ? (rightClearance / rightCount) : 0.0;
                avoidTurnDir = (avgLeft >= avgRight) ? 1 : -1;
            }
            double turnSpeed = avoidTurnDir * MAX_SPEED * 0.22;
            leftMotor->setVelocity(-turnSpeed);
            rightMotor->setVelocity(turnSpeed);
        }
        else {
            avoidTurnDir = 0;
            Cell nextCell;
            if (!planner.getNextStep(nextCell, robotYaw)) {
                // Run a stationary LiDAR ray-clear pass before unblocking inflation margin
                planner.updateMapFromLidar(hitCells, freeCells, INFLATION_RADIUS);
                if (!planner.recoverFromBlockedStart() || !planner.getNextStep(nextCell, robotYaw)) {
                    leftMotor->setVelocity(0.0);
                    rightMotor->setVelocity(0.0);
                    std::cout << "No valid path found! Current grid: (" << currentGrid.x << ", " << currentGrid.y << ")\n";
                    continue;
                }
            }

            auto [targetX, targetY] = planner.getLookaheadTarget(robotX, robotY, 0.35);
            double targetAngle = std::atan2(targetY - robotY, targetX - robotX);
            double angleError = std::atan2(std::sin(targetAngle - robotYaw), std::cos(targetAngle - robotYaw));
            double signedOmega = deltaYaw / dt;

            if (std::abs(angleError) > 0.85) {
                double turnSpeed = std::clamp(1.1 * angleError, -MAX_SPEED * 0.22, MAX_SPEED * 0.22);
                leftMotor->setVelocity(-turnSpeed);
                rightMotor->setVelocity(turnSpeed);
            }
            else {
                double effectiveError = (std::abs(angleError) < 0.03) ? 0.0 : angleError;
                double forward = MAX_SPEED * 0.65 * std::max(0.35, std::cos(effectiveError));
                double turn = 1.05 * effectiveError - 0.18 * signedOmega;
                turn = std::clamp(turn, -MAX_SPEED * 0.25, MAX_SPEED * 0.25);

                leftMotor->setVelocity(std::clamp(forward - turn, -MAX_SPEED, MAX_SPEED));
                rightMotor->setVelocity(std::clamp(forward + turn, -MAX_SPEED, MAX_SPEED));
            }
        }
    }


    delete robot;
    return 0;
}