#include "DxLib.h"
#include <stdlib.h>
#include <time.h>
#include "Input.h"
#include <vector>
#include <queue>
#include <algorithm>
#include <math.h>

namespace
{
    const int BOX_SIZE = 30;
    const int MAZE_WIDTH = 41;
    const int MAZE_HEIGHT = 21;

    const int WIN_WIDTH = MAZE_WIDTH * BOX_SIZE;
    const int WIN_HEIGHT = MAZE_HEIGHT * BOX_SIZE;

    const int WALL = 0;
    const int ROAD = 1;

    const int COLOR_WALL = GetColor(10, 10, 20);
    const int COLOR_ROAD = GetColor(255, 255, 255);
    const int COLOR_PATH = GetColor(0, 200, 255);     // 最短経路：スカイブルー
    const int COLOR_POINT = GetColor(255, 100, 0);    // スタート・ゴール
}

struct Point {
    int x, y;
    bool operator==(const Point& other) const { return x == other.x && y == other.y; }
};

// A*生成用のエッジ構造体
struct AStarEdge {
    Point from, to;
    int cost;      // ランダムな重み
    float heuristic; // ゴール（右下）への近さバイアス

    // スコア = 実コスト + 推定コスト（A*の基本式 f = g + h）
    float score() const { return (float)cost + heuristic; }
    bool operator>(const AStarEdge& other) const { return score() > other.score(); }
};

int maze[MAZE_HEIGHT][MAZE_WIDTH];
bool isShortestPath[MAZE_HEIGHT][MAZE_WIDTH];

// --- 1. ダイクストラ法（最短経路探索） ---
void solveDijkstra(Point start, Point goal) {
    int dist[MAZE_HEIGHT][MAZE_WIDTH];
    static Point parent[MAZE_HEIGHT][MAZE_WIDTH];
    for (int y = 0; y < MAZE_HEIGHT; y++) {
        for (int x = 0; x < MAZE_WIDTH; x++) {
            dist[y][x] = 1000000;
            isShortestPath[y][x] = false;
        }
    }

    struct Node {
        Point pos; int cost;
        bool operator>(const Node& other) const { return cost > other.cost; }
    };
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;

    dist[start.y][start.x] = 0;
    pq.push({ start, 0 });

    int dx[] = { 0, 0, -1, 1 }, dy[] = { -1, 1, 0, 0 };
    while (!pq.empty()) {
        Node current = pq.top(); pq.pop();
        if (current.cost > dist[current.pos.y][current.pos.x]) continue;
        if (current.pos == goal) break;

        for (int i = 0; i < 4; i++) {
            int nx = current.pos.x + dx[i], ny = current.pos.y + dy[i];
            if (nx >= 0 && nx < MAZE_WIDTH && ny >= 0 && ny < MAZE_HEIGHT && maze[ny][nx] == ROAD) {
                if (dist[ny][nx] > dist[current.pos.y][current.pos.x] + 1) {
                    dist[ny][nx] = dist[current.pos.y][current.pos.x] + 1;
                    parent[ny][nx] = current.pos;
                    pq.push({ {nx, ny}, dist[ny][nx] });
                }
            }
        }
    }

    Point curr = goal;
    if (dist[goal.y][goal.x] < 1000000) {
        while (!(curr.x == start.x && curr.y == start.y)) {
            isShortestPath[curr.y][curr.x] = true;
            curr = parent[curr.y][curr.x];
        }
        isShortestPath[start.y][start.x] = true;
    }
}

// --- 2. A*風迷路生成（ゴールへの推定距離を利用） ---
void generateMazeAStar() {
    for (int y = 0; y < MAZE_HEIGHT; y++)
        for (int x = 0; x < MAZE_WIDTH; x++) maze[y][x] = WALL;

    std::priority_queue<AStarEdge, std::vector<AStarEdge>, std::greater<AStarEdge>> pq;
    Point goal = { MAZE_WIDTH - 2, MAZE_HEIGHT - 2 };

    auto getHeuristic = [&](int x, int y) {
        // マンハッタン距離：ゴールに近づくほど値が小さくなる
        return (float)(abs(goal.x - x) + abs(goal.y - y));
        };

    auto addEdges = [&](int x, int y) {
        int dx[] = { 0, 0, -2, 2 }, dy[] = { -2, 2, 0, 0 };
        for (int i = 0; i < 4; i++) {
            int nx = x + dx[i], ny = y + dy[i];
            if (nx > 0 && nx < MAZE_WIDTH - 1 && ny > 0 && ny < MAZE_HEIGHT - 1 && maze[ny][nx] == WALL) {
                // コストはランダムだが、ヒューリスティック(ゴールへの距離)で優先度を変える
                pq.push({ {x, y}, {nx, ny}, rand() % 50, getHeuristic(nx, ny) });
            }
        }
        };

    maze[1][1] = ROAD;
    addEdges(1, 1);

    while (!pq.empty()) {
        AStarEdge e = pq.top(); pq.pop();
        if (maze[e.to.y][e.to.x] == ROAD) continue;

        maze[e.to.y][e.to.x] = ROAD;
        maze[(e.from.y + e.to.y) / 2][(e.from.x + e.to.x) / 2] = ROAD;
        addEdges(e.to.x, e.to.y);
    }
}

void setup() {
    generateMazeAStar();
    solveDijkstra({ 1, 1 }, { MAZE_WIDTH - 2, MAZE_HEIGHT - 2 });
}

int WINAPI WinMain(_In_ HINSTANCE hInstance, _In_opt_ HINSTANCE hPrevInstance, _In_ LPSTR lpCmdLine, _In_ int nCmdShow) {
    ChangeWindowMode(true);
    SetGraphMode(WIN_WIDTH, WIN_HEIGHT, 32);
    if (DxLib_Init() == -1) return -1;
    SetDrawScreen(DX_SCREEN_BACK);
    srand((unsigned int)time(NULL));
    Input::Initialize(GetMainWindowHandle());

    setup();

    while (ProcessMessage() == 0) {
        ClearDrawScreen();
        Input::Update();
        if (Input::IsKeyDown(DIK_SPACE)) setup();
        if (CheckHitKey(KEY_INPUT_ESCAPE)) break;

        for (int y = 0; y < MAZE_HEIGHT; y++) {
            for (int x = 0; x < MAZE_WIDTH; x++) {
                int color = (maze[y][x] == WALL) ? COLOR_WALL : COLOR_ROAD;
                DrawBox(x * BOX_SIZE, y * BOX_SIZE, (x + 1) * BOX_SIZE, (y + 1) * BOX_SIZE, color, TRUE);
                if (isShortestPath[y][x])
                    DrawBox(x * BOX_SIZE + 10, y * BOX_SIZE + 10, (x + 1) * BOX_SIZE - 10, (y + 1) * BOX_SIZE - 10, COLOR_PATH, TRUE);
            }
        }
        ScreenFlip();
    }
    Input::Release();
    DxLib_End();
    return 0;
}