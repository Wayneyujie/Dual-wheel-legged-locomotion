#pragma once
#include <vector>
#include <queue>
#include <unordered_set>
#include <limits>
#include <opencv2/opencv.hpp>
#include <cmath>

struct Point
{
    int x, y;
    double f, g, h;
    Point *parent;
    Point(int _x = 0, int _y = 0) : x(_x), y(_y), f(0), g(0), h(0), parent(nullptr) {}
    Point(int _x, int _y, double _g, double _h, Point* p = nullptr)
        : x(_x), y(_y), g(_g), h(_h), parent(p) { f = g + h; }
    bool operator==(const Point &rhs) const { return x == rhs.x && y == rhs.y; }
};

namespace pathplanning
{
class Astar
{
public:
    Astar() {}
    ~Astar() {}
    void InitAstar(const cv::Mat& map)
    {
        mMap = map.clone();
        rows = mMap.rows;
        cols = mMap.cols;
    }

    // A* path planning from start to end. The result is stored in pathList.
    // 如果终点无法到达，则返回能够到达且距离终点最近的点对应的路径
    // 修改: 轨迹需要和障碍物间隔一个点
    bool PathPlanning(const Point& startPoint, const Point& endPoint, std::vector<Point>& pathList)
    {
        pathList.clear();
        if (!IsSafe(startPoint))
            return false;

        std::priority_queue<NodePtr, std::vector<NodePtr>, CompareNode> openList;
        std::vector<std::vector<bool>> closed(rows, std::vector<bool>(cols, false));
        Point *start = new Point(startPoint.x, startPoint.y);
        start->g = 0;
        start->h = CalcH(startPoint, endPoint);
        start->f = start->g + start->h;
        openList.push(start);

        std::vector<std::vector<double>> gScore(rows, std::vector<double>(cols, std::numeric_limits<double>::max()));
        gScore[start->y][start->x] = 0;

        bool found = false;
        Point *finalNode = nullptr;

        // 记录到终点最近的可达点
        double minDistToGoal = std::numeric_limits<double>::max();
        Point* nearestNode = nullptr;

        while (!openList.empty()) {
            Point* current = openList.top();
            openList.pop();

            // 如果到达终点
            if (*current == endPoint && IsSafe(endPoint)) {
                found = true;
                finalNode = current;
                break;
            }
            closed[current->y][current->x] = true;

            // 检查是否是到终点最近的点（不要求walkable，因为当前已可到达）
            double curDist = CalcH(*current, endPoint);
            if (curDist < minDistToGoal) {
                minDistToGoal = curDist;
                nearestNode = current;
            }

            // 支持8方向移动（包括对角线）
            for (int i = 0; i < 8; ++i) {
                int newX = current->x + dir[i][0];
                int newY = current->y + dir[i][1];

                if (newX < 0 || newX >= cols || newY < 0 || newY >= rows)
                    continue;
                if (closed[newY][newX] || !IsSafe(Point(newX, newY)))
                    continue;

                // 对角线移动代价为 √2，直线移动代价为 1.0
                double step = (std::abs(dir[i][0]) + std::abs(dir[i][1]) == 2) ? 1.41421356237 : 1.0;

                // 计算转弯代价，避免直角转弯
                double turnCost = CalcTurnCost(current, i);
                double tentative_gScore = current->g + step + turnCost;
                if (tentative_gScore < gScore[newY][newX]) {
                    gScore[newY][newX] = tentative_gScore;
                    Point* succ = new Point(newX, newY);
                    succ->parent = current;
                    succ->g = tentative_gScore;
                    succ->h = CalcH(Point(newX, newY), endPoint);
                    succ->f = succ->g + succ->h;
                    openList.push(succ);
                }
            }
        }

        if (found || nearestNode != nullptr) {
            // 回溯路径，如果需要顺序从起点到终点，可以reverse
            std::vector<Point> rev;
            Point* node = found ? finalNode : nearestNode;
            while (node) {
                rev.push_back(*node);
                node = node->parent;
            }
            pathList.assign(rev.rbegin(), rev.rend());
        }
        {
            // 释放动态分配节点
            std::unordered_set<Point*> visited;
            // 标记finalNode链上的节点
            Point* node = found ? finalNode : nearestNode;
            while (node) {
                visited.insert(node);
                node = node->parent;
            }
            // 回收openList中剩余节点
            while (!openList.empty()) {
                Point* node = openList.top();
                openList.pop();
                if (!visited.count(node)) {
                    visited.insert(node);
                }
            }
            for (Point* p : visited) {
                delete p;
            }
        }
        return found || (nearestNode != nullptr);
    }

private:
    typedef Point* NodePtr;
    struct CompareNode
    {
        bool operator()(const NodePtr& lhs, const NodePtr& rhs) const
        {
            return lhs->f > rhs->f;
        }
    };

    cv::Mat mMap;
    int rows = 0, cols = 0;
    // 支持8方向移动：右、下、左、上、右下、左下、左上、右上
    const int dir[8][2] = { {1,0}, {0,1}, {-1,0}, {0,-1}, {1,1}, {-1,1}, {-1,-1}, {1,-1} };

    double CalcH(const Point& a, const Point& b) const
    {
        // 对于8方向移动，使用欧氏距离作为启发式函数（可接受的且较准确）
        int dx = std::abs(a.x - b.x);
        int dy = std::abs(a.y - b.y);
        return std::sqrt(dx * dx + dy * dy);
    }

    // 计算转弯代价，避免直角转弯（90度转弯）
    double CalcTurnCost(Point* current, int newDir) const
    {
        if (current->parent == nullptr)
            return 0.0;  // 起点没有转弯

        // 计算从父节点到当前节点的方向
        int dx1 = current->x - current->parent->x;
        int dy1 = current->y - current->parent->y;

        // 计算从当前节点到新节点的方向
        int dx2 = dir[newDir][0];
        int dy2 = dir[newDir][1];

        // 计算两个方向向量的点积
        int dot = dx1 * dx2 + dy1 * dy2;

        // 计算两个方向向量的模长
        double len1 = std::sqrt(dx1 * dx1 + dy1 * dy1);
        double len2 = std::sqrt(dx2 * dx2 + dy2 * dy2);

        if (len1 < 1e-5 || len2 < 1e-5)
            return 0.0;

        // 计算夹角余弦值
        double cosAngle = dot / (len1 * len2);

        // 如果夹角接近90度（cos接近0），增加较大代价
        // 如果夹角是180度（反向，cos接近-1），增加更大代价
        // 如果夹角是0度（同向，cos接近1），无额外代价
        if (cosAngle < -0.5) {
            // 反向转弯，代价最大
            return 2.0;
        } else if (std::abs(cosAngle) < 0.1) {
            // 90度直角转弯，增加较大代价
            return 1.5;
        } else if (std::abs(cosAngle) < 0.7) {
            // 45度转弯，增加较小代价
            return 0.3;
        }
        // 同向或接近同向，无额外代价
        return 0.0;
    }

    // 判定该点及其周围一圈内是否都有可行空间，确保路径和障碍物间隔一个点距离
    bool IsSafe(const Point& pt) const
    {
        if (pt.x < 0 || pt.x >= cols || pt.y < 0 || pt.y >= rows)
            return false;

        for (int dx = -1; dx <= 1; dx++) {
            for (int dy = -1; dy <= 1; dy++) {
                int nx = pt.x + dx;
                int ny = pt.y + dy;
                if (nx < 0 || nx >= cols || ny < 0 || ny >= rows)
                    return false;
                uchar val = mMap.at<uchar>(ny, nx);
                // surround buffer: 必须要可行点，不能是障碍也不能是未知
                if (val <= 128)
                    return false;
            }
        }
        return true;
    }
};
} // namespace pathplanning

