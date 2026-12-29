#pragma once
#include "assembly.h"

namespace geo {

std::function<float(const Vertex&)> channel(int k);            // binds a whole mesh to one lumped temperature
Mesh coreMesh(float w, float h, float t);                      // radiator core, centred, faces along +-Z
Mesh fanMesh(float R);                                         // axis +Y, blades push towards +Y
void hose(Mesh& out, Mesh& clamps, const Path& p, float r, const std::function<float(const Vertex&)>& bind);
Mesh fitting(float r);                                         // swaged end of a braided line, axis +Y
void braided(Mesh& out, const std::vector<Vec3>& pts, float r, int chan);
Path beltRun(const std::vector<std::pair<Vec2, float>>& w, float x);      // round circles given in (z, y), counter-clockwise
Mesh beltMesh(const Path& run, float halfWidth);               // ribbed belt along such a run
Mesh pulley(float r, float w, bool ribs);                      // axis +Y, centred

struct Stand {                                                 // the frame of square tube that the Civic's engine is shown on
    Mesh m;
    float floorY;
    void beam(Vec3 p, Vec3 q, float w);
    void post(float x, float z, float top);                    // from a foot bolted to the floor
};

}  // namespace geo
