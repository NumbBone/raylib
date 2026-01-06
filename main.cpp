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

    // world collisions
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
        // 1. Integrate velocities and positions
        for (int i = 0; i < points.size(); i++) {
            if (i == draggedPointIndex) continue;
            points[i].vel = Vector2Add(points[i].vel, Vector2Scale(gravity, dt));
            points[i].pos = Vector2Add(points[i].pos, Vector2Scale(points[i].vel, dt));
        }

        // 2. Collision response with world
        for (auto &p : points) {
            collision c = find_collision(p.pos, w);
            if (c.depth < 0.f) continue;
            p.pos = Vector2Add(p.pos, Vector2Scale(c.normal, c.depth));
            auto vn = Vector2Scale(c.normal, Vector2DotProduct(c.normal, p.vel));
            auto vt = Vector2Subtract(p.vel, vn);
            vn = Vector2Scale(vn, -elasticity);
            vt = Vector2Scale(vt, std::exp(-friction * dt));
            p.vel = Vector2Add(vn, vt);
        }

        for (int i = 0; i < points.size(); i++) {
            for (int j = i + 1; j < points.size(); j++) {
                Vector2 delta = Vector2Subtract(points[j].pos, points[i].pos);
                float distance = Vector2Length(delta);
                float minDistance = NODE_RADIUS + NODE_RADIUS; // sum of radii

                if (distance < minDistance && distance > 0.0001f) {

                    Vector2 normal = Vector2Scale(delta, 1.0f / distance);
                    float overlap = minDistance - distance;
                    Vector2 separation = Vector2Scale(normal, overlap * 0.5f + 0.001f);

                    points[i].pos = Vector2Subtract(points[i].pos, separation);
                    points[j].pos = Vector2Add(points[j].pos, separation);

                    Vector2 relativeVel = Vector2Subtract(points[j].vel, points[i].vel);
                    float velAlongNormal = Vector2DotProduct(relativeVel, normal);

                    if (velAlongNormal < 0) {
                        Vector2 impulse = Vector2Scale(normal, -velAlongNormal * 0.5f * elasticity);
                        points[i].vel = Vector2Subtract(points[i].vel, impulse);
                        points[j].vel = Vector2Add(points[j].vel, impulse);
                    }
                }
            }
        }

        // 3. Constraint resolution (run every frame)
        for (auto const& c : constraints) {
            Vector2& p0 = points[c.index0].pos;
            Vector2& p1 = points[c.index1].pos;

            Vector2 delta = Vector2Subtract(p1, p0);
            float length = Vector2Length(delta);
            if (length == 0) length = 0.0001f;

            float diff = (length - c.dist) / length;
            Vector2 correction = Vector2Scale(delta, 0.5f * diff);
            p0 = Vector2Add(p0, correction);
            p1 = Vector2Subtract(p1, correction);
        }
    }
};

int main() {
    InitWindow(800, 600, "Physics Engine - Drag & Drop");
    SetTargetFPS(60);

    engi engine;
    engine.points.push_back({{400, 100}, {0, 0}});
    engine.points.push_back({{350, 150}, {0, 0}});
    engine.points.push_back({{450, 150}, {0, 0}});

    constrains constrain;
    constrain.index0 = 0;
    constrain.index1 = 1;
    engine.constraints.push_back(constrain);

    constrains constrain2;
    constrain2.index0 = 2; 
    constrain2.index1 = 0; 
    engine.constraints.push_back(constrain2);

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

        for (int i = 0; i < engine.constraints.size(); i++)
        {
            DrawLineEx(
            engine.points[engine.constraints[i].index0].pos,
            engine.points[engine.constraints[i].index1].pos,
            10.0f,
            DARKGRAY
            );
        };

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