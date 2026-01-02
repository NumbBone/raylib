#include "raylib.h"
#include <vector>
#include <cmath>
#include <raymath.h>
#include <iostream>

const Color NODE_COLOR = BLACK;
const Color NODE_HOVER = RED;
const float NODE_RADIUS = 15.0f;

struct point_mass {
    Vector2 pos;
    Vector2 vel;
};

struct world {
    std::vector<Vector2> borders; 
};

struct collision {
    Vector2 normal;
    float depth = -1.0f;
};

struct constrains{
    size_t index0, index1;
    float dist = 200;
};

collision find_collision(Vector2 position, const world &w) {
    collision c;
    float left = w.borders[0].x;
    float right = w.borders[1].x;
    float top = w.borders[0].y;
    float bottom = w.borders[2].y;

    if (position.x - NODE_RADIUS < left) {
        float pen = left - (position.x - NODE_RADIUS); 
        if (pen > c.depth) {
            c.depth = pen;
            c.normal = Vector2{1.0f, 0.0f};
        }
    }

    // Right
    if (position.x + NODE_RADIUS > right) {
        float pen = (position.x + NODE_RADIUS) - right;
        if (pen > c.depth) {
            c.depth = pen;
            c.normal = Vector2{-1.0f, 0.0f};
        }
    }

    if (position.y - NODE_RADIUS < top) {
        float pen = top - (position.y - NODE_RADIUS);
        if (pen > c.depth) {
            c.depth = pen;
            c.normal = Vector2{0.0f, 1.0f};
        }
    }

    if (position.y + NODE_RADIUS > bottom) {
        float pen = (position.y + NODE_RADIUS) - bottom;
        if (pen > c.depth) {
            c.depth = pen;
            c.normal = Vector2{0.0f, -1.0f};
        }
    }

    return c;
}

struct engi {
    std::vector<point_mass> points;
    std::vector<constrains> constraints;
    Vector2 gravity = {0, 500};
    int draggedPointIndex = -1;
    float elasticity = 0.6f;
    float friction = 2.0f;

    void update(float dt, const world &w) {
        // Velocity integration
        for (int i = 0; i < points.size(); i++) {
            if (i == draggedPointIndex) continue;
            points[i].vel = Vector2Add(points[i].vel, Vector2Scale(gravity, dt));
            points[i].pos = Vector2Add(points[i].pos, Vector2Scale(points[i].vel, dt));
        }

        // Collision response
        for (auto &p : points) {
            collision c = find_collision(p.pos, w);

            // Check if collision took place
            if (c.depth < 0.f) continue;

            // Resolve the constraint
            p.pos = Vector2Add(p.pos, Vector2Scale(c.normal, c.depth));

            // Compute the normal & tangential velocity
            auto vn = Vector2Scale(c.normal, Vector2DotProduct(c.normal, p.vel));
            auto vt = Vector2Subtract(p.vel, vn);

            // Apply bouncing
            vn = Vector2Scale(vn, -elasticity);

            // Apply friction
            vt = Vector2Scale(vt, std::exp(-friction * dt));

            // Add up the new velocity
            p.vel = Vector2Add(vn, vt);

        for (auto const& c : constraints)
        {
            Vector2& p0 = points[c.index0].pos;
            Vector2& p1 = points[c.index0].pos;

            Vector2 delta = Vector2Subtract(p0, p1);
            float length = Vector2Length(delta);

            Vector2 req_delta = Vector2Scale(delta, (c.dist / length));
            Vector2 offset = Vector2Subtract(req_delta, delta);

            std::cout << "Vector reqdelta:" << req_delta.x << " " << req_delta.y << std::endl;

            p0 = Vector2Scale(offset, -0.5);
            p1 = Vector2Scale(offset,  0.5);
        }
    }
}
};

int main() {
    InitWindow(800, 600, "Physics Engine - Drag & Drop");
    SetTargetFPS(60);

    engi engine;
    engine.points.push_back({{400, 100}, {0, 0}});
    engine.points.push_back({{350, 150}, {0, 0}});

    constrains constrain;
    constrain.index0 = 0;
    constrain.index1 = 1;

    world the_world;
    int screenW = GetScreenWidth();
    int screenH = GetScreenHeight();
    the_world.borders = {
        Vector2{0.0f, 0.0f},
        Vector2{(float)screenW, 0.0f},
        Vector2{(float)screenW, (float)screenH},
        Vector2{0.0f, (float)screenH}
    };

    // Track previous mouse position to compute mouse velocity
    Vector2 prevMousePos = GetMousePosition();
    Vector2 mouseVel = {0.0f, 0.0f};

    while (!WindowShouldClose()) {
        float dt = GetFrameTime();
        Vector2 mousePos = GetMousePosition();

        // Compute mouse velocity (pixels per second). Guard against dt == 0.
        float invDt = dt > 0.000001f ? 1.0f / dt : 0.0f;
        mouseVel = Vector2Scale(Vector2Subtract(mousePos, prevMousePos), invDt);

        // --- INTERACTION LOGIC ---
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            // Check if we clicked on any point
            for (int i = 0; i < engine.points.size(); i++) {
                if (CheckCollisionPointCircle(mousePos, engine.points[i].pos, NODE_RADIUS)) {
                    engine.draggedPointIndex = i;
                    break; 
                }
            }
        }

        if (IsMouseButtonReleased(MOUSE_BUTTON_LEFT)) {
            engine.draggedPointIndex = -1; // Let go
        }

        // Move the dragged point and make it inherit the current mouse velocity
        if (engine.draggedPointIndex != -1) {
            engine.points[engine.draggedPointIndex].pos = mousePos;
            engine.points[engine.draggedPointIndex].vel = mouseVel;
        }

        engine.update(dt, the_world);

        // --- DRAWING ---
        BeginDrawing();
        ClearBackground(RAYWHITE);

        for (int i = 0; i < engine.points.size(); i++) {
            Color currentColor = NODE_COLOR;

            // Change color if hovering OR dragging
            if (CheckCollisionPointCircle(mousePos, engine.points[i].pos, NODE_RADIUS) || engine.draggedPointIndex == i) {
                currentColor = NODE_HOVER;
            }

            DrawCircleV(engine.points[i].pos, NODE_RADIUS, currentColor);
        }

        EndDrawing();

        // Save mouse position for next frame's velocity calculation
        prevMousePos = mousePos;
    }

    CloseWindow();
    return 0;
};