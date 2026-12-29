// view (the stand-in until w9-plumbing's is merged: its lens only, with nothing bent): where in the picture a point of
// the camera's frame is seen, and which way a place in the picture looks. A place is a share of the picture's width
// and height from its top left corner.
#ifndef KILO_MIND_STATE_VIEW_H
#define KILO_MIND_STATE_VIEW_H

namespace kilo {
namespace state {
struct Body;

struct P3 {
  double x = 0, y = 0, z = 0;
};
bool seen_at(const Body& body, const P3& in_camera, double* u, double* v);
P3 looks_along(const Body& body, double u, double v);
double px_per_deg(const Body& body, int width);

}  // namespace state
}  // namespace kilo

#endif
