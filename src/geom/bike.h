#pragma once
#include "assembly.h"

// What both motorcycles are made of: gears, clutch plates, chain drive, radiator, and the joints of their exhausts.
namespace geo {

// Outlines given as (y, z), extruded along +X
inline const Xform kAlongX{{0, 1, 0}, {0, 0, 1}, {1, 0, 0}, {}};
inline Vec2 yz(Vec3 p) { return {p.y, p.z}; }
std::vector<Vec2> spur(int teeth, float module, float phase);                       // straight-cut gear with a tooth at the angle phase
float meshPhase(int teethA, float phaseA, int teethB, Vec2 a, Vec2 b);              // phase of gear B at b that lets it mesh with A at a
Mesh clutchPlate(float ro, float ri, float t, int tabs, bool outside);              // friction or steel plate: ring with tabs outside or teeth inside

// Six pairs of gears between the shafts at from and at to, the first of them at x0, the last at x0 + span; place says which gear
// sits where. Those on the first shaft are fixed to it and added to its mesh; each of their partners runs free at its own speed.
// turn: 1 or -1, which way they go with the bike rolling ahead
void gearPairs(BuildContext& c, Mesh& shaft, const int (&in)[6], const int (&out)[6], const int (&place)[6], Vec3 from, Vec3 to, float x0, float span, float turn, Vec3 explode);
std::vector<Vec2> driveSprocket(float pitch, int teeth, float& pr);                 // of a roller chain, with deeper teeth than a timing chain's
// Rear sprocket and the chain to it, in the plane x. side: 1 or -1, which way is out from the wheel; turn: as above
void finalDrive(BuildContext& c, Vec3 out, Vec3 rear, float x, float pitch, int small, int big, float side, float turn);

// Radiator with two fans and the oil cooler below. Local z of either frame faces the wind; ahead: where that comes from
void bikeRadiator(BuildContext& c, const Xform& water, const Xform& oil, Vec3 inlet, Vec3 outlet, Vec3 ahead);

Mesh bead(float r, float t = 0.0013f);                                              // weld around an exhaust tube
Mesh mergeTwo(Vec3 p, Vec3 q, float rIn, Vec3 hub, Vec3 ax, float rOut, float len, float wall = 0.0019f);      // two tubes side by side melting into one along ax

}  // namespace geo
