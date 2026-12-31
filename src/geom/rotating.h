#pragma once
#include "assembly.h"
#include "../core/kinematics.h"

// Shapes of the crank train and the valve gear that more than one engine is made of
namespace geo {

// Extrusion axis (+Z) turned onto the crank axis (+X); outline x -> up, y -> -z (direction of rotation).
inline const Xform kToCrank{{0, 1, 0}, {0, 0, -1}, {-1, 0, 0}, {}};

Vec3 pinDir(float phi);                                         // at crank angle phi from vertical, in the direction of rotation
Mesh rodMesh(const Datums& d, const EngineSpec& s);             // big end at the origin, small end at +Y, crank axis along x
Mesh pistonMesh(const Datums& d, const EngineSpec& s);          // wrist pin at the origin, crown at +Y
Mesh valveMesh(float dia, float stem, float len);               // face at y = 0, stem towards +Y
std::vector<Vec2> lobeOutline(const v10::CamProfile& cam, const Datums& d);      // nose along +x
std::vector<Vec2> sprocket(float pitch, int teeth, float& pr);  // pr: receives the pitch radius
std::vector<Vec2> circle(float r, int n, Vec2 c = {});
// Chain of bank b in the plane x with its links and guides, round the crank's sprocket and those of both camshafts; cp: its pitch
void timingChain(BuildContext& c, int b, float x, float cp, float rCrank, float rCam, float teeth);

}  // namespace geo
