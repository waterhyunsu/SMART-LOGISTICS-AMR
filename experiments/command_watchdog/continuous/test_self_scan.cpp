#include "self_scan.hpp"
#include <cassert>
#include <sstream>

using namespace moveit_guard::continuous;
int main() {
  // Synthetic post at 45 degrees, front at 0.160706 m.
  const std::string profile =
    "base_scan_mm_v1 -190 190 -190 190 "
    "120 120 9 1 120 -120 9 3 -120 120 9 1 -120 -120 9 1";
  std::istringstream src(profile);
  const auto model = read_geometry(src);
  for (const auto & text : {profile+" 1", profile.substr(0, 40), std::string(""),
                           profile+"x", profile.substr(0,profile.size()-1)+"6"}) {
    std::istringstream bad(text);
    try { read_geometry(bad); assert(false); } catch (const std::invalid_argument &) {}
  }
  sensor_msgs::msg::LaserScan raw;
  raw.header.stamp.sec=1; raw.header.frame_id="base_scan";
  raw.range_min=.16; raw.range_max=8;
  raw.angle_increment=std::acos(-1.)/180;
  raw.angle_max=359*raw.angle_increment;
  raw.ranges.assign(360,2.f);
  raw.ranges[45]=.161f;
  raw.ranges[315]=.163f;
  raw.ranges[135]=.159f;
  raw.ranges[225]=.163f;
  raw.ranges[46]=.75f;
  raw.ranges[44]=.25f;
  auto split = split_scan(raw,model,true);
  auto & out = split.obstacles;
  assert(std::isnan(split.visibility.ranges[46]) && std::isnan(split.visibility.ranges[44]));
  assert(split.visibility.ranges[65]==2.f);
  assert(out.header == raw.header && raw.ranges[45]==.161f);
  // A near neighbour can be an external target against the support.
  assert(out.ranges[45]==.161f && std::isnan(out.ranges[315]));
  assert(out.ranges[135]==.159f && out.ranges[225]==.163f);
  assert(out.ranges[46]==.75f && out.ranges[44]==.25f);
  assert(ros_input::scan(out,true).raw_near_hits==4);
  for (float flank : {0.f, .155f, .30f, 8.f, 100.f, NAN, INFINITY}) {
    raw.ranges[44]=flank;
    assert(split_scan(raw,model,true).obstacles.ranges[45]==.161f);
  }
  raw.ranges[44]=2.f;
  assert(std::isnan(split_scan(raw,model,true).obstacles.ranges[45]));
  auto edge=model;
  edge.posts[0]={.12,.12,.0035,.002};
  edge.posts[1]={.12,-.12,.0035,.002};
  edge.max_x_m=.124;
  assert(edge.valid());
  // The hit itself is inside but its possible range and bearing span the edge.
  raw.ranges[315]=.168f;
  assert(edge.is_self(315*double(raw.angle_increment),raw.ranges[315]));
  assert(split_scan(raw,edge,true).obstacles.ranges[315]==.168f);
  // The physical LDS range applies even when the driver declares 0..100.
  auto zero_min=raw;
  zero_min.range_min=0; zero_min.range_max=100;
  zero_min.ranges[44]=9.f;
  assert(split_scan(zero_min,model,true).obstacles.ranges[45]==.161f);
  assert(std::isnan(split_scan(zero_min,model,true).visibility.ranges[44]));
  auto early=model;
  early.posts[0]={.117,.117,.009,.004};
  zero_min.ranges[44]=2.f;
  for(float r : {.158f,.160f}) {
    zero_min.ranges[45]=r;
    assert(split_scan(zero_min,early,true).obstacles.ranges[45]==r);
  }
  // Diagnostic-only relay uses angular bands and preserves the raw input.
  auto sample=raw;
  sample.ranges.assign(360,2.f);
  sample.ranges[56]=.158f;
  sample.ranges[58]=.165f;
  for (int mm=155; mm<=162; ++mm) {
    auto scan=sample;
    scan.ranges[305]=mm/1000.f;
    const auto views=inspection_views(scan);
    assert(std::isnan(views.obstacles.ranges[305]));
    assert(std::isnan(views.visibility.ranges[305]));
    assert(ros_input::scan(views.obstacles,false).raw_near_hits==0);
    assert(scan.ranges[305]==mm/1000.f);
  }
  for (int mm=158; mm<=165; ++mm) {
    auto scan=sample;
    scan.ranges[56]=mm/1000.f;
    const auto views=inspection_views(scan);
    assert(std::isnan(views.obstacles.ranges[56]));
    assert(std::isnan(views.visibility.ranges[56]));
    assert(scan.ranges[56]==mm/1000.f);
  }
  for (float r : {.25f,.30f}) {
    auto scan=sample;
    scan.ranges[0]=r;
    const auto views=inspection_views(scan);
    assert(views.obstacles.ranges[0]==r);
    assert(ros_input::scan(views.obstacles,false).raw_near_hits==1);
  }
  for (int i : {0,54,60,302,309,120,124}) {
    auto scan=sample;
    scan.ranges[i]=.160f;
    assert(inspection_views(scan).obstacles.ranges[i]==.160f);
  }
  for (int i : {55,59,303,308}) {
    auto scan=sample;
    scan.ranges[i]=.166f;
    assert(inspection_views(scan).obstacles.ranges[i]==.166f);
  }
  assert(front_post_candidate(-57.5,.150f) && front_post_candidate(-51.5,.165f));
  assert(front_post_candidate(55.,.155f) && front_post_candidate(59.,.165f));
  assert(!front_post_candidate(55.,.154f) && !front_post_candidate(-57.5,.149f));
  assert(!front_post_candidate(-57.51,.155f) && !front_post_candidate(59.01,.155f));

  // Classroom profile with a synthetic, surveyed interior and post envelopes.
  // The under-range point and the second point in the pair remain unknown.
  std::istringstream survey("base_scan_mm_v2 -180 180 -190 190 "
    "90 130 10 2 90 -130 16 2 -90 130 40 2 -55 -130 10 2");
  const auto classroom=read_geometry(survey);
  auto field=raw;
  field.ranges.assign(360,2.f);
  field.ranges[307]=.155f;
  field.ranges[306]=.165f;
  field.ranges[121]=.164f;
  field.ranges[124]=.194f;
  const auto off=split_scan(field,classroom);
  assert(off.obstacles.ranges==field.ranges);
  const auto posts=split_scan(field,classroom,true);
  const auto diagnostic=ros_input::scan(field,false);
  assert(diagnostic.raw_near_hits==4 && diagnostic.post_candidates==4);
  assert(!diagnostic.coverage_ok);
  assert(ros_input::scan(posts.obstacles,true).raw_near_hits==0);
  for (auto i : {307,306,121,124}) {
    assert(std::isnan(posts.obstacles.ranges[i]));
    assert(std::isnan(posts.visibility.ranges[i]));
    assert(field.ranges[i]>0);
  }
  assert(ros_input::scan(split_scan(field,model,true).obstacles,true).raw_near_hits==4);
  for (auto i : {0,305,123}) {
    auto target=field;
    target.ranges[i]=.25f;
    const auto retained=split_scan(target,classroom,true);
    assert(retained.obstacles.ranges[i]==.25f);
    assert(ros_input::scan(retained.obstacles,true).raw_near_hits==1);
  }
  for (float depth : {.55f,.72f}) {
    auto target=field;
    target.ranges[20]=depth;
    const auto retained=split_scan(target,classroom,true);
    assert(retained.obstacles.ranges[20]==depth);
    assert(retained.visibility.ranges[20]==depth);
  }
  // The classroom option must not fall through to the v1 surface rule.
  auto outside=classroom;
  outside.posts[0]=model.posts[0];
  auto extra=field;
  extra.ranges[45]=.161f;
  assert(split_scan(extra,outside,true).obstacles.ranges[45]==.161f);
  for (float r : {.149f,.166f}) {
    extra=field;
    extra.ranges[307]=r;
    assert(split_scan(extra,classroom,true).obstacles.ranges[307]==r);
  }
  extra=field;
  extra.ranges[124]=.190f;
  assert(split_scan(extra,classroom,true).obstacles.ranges[124]==.190f);
  auto narrow=classroom;
  narrow.posts[2].radius_m=.010;
  assert(split_scan(field,narrow,true).obstacles.ranges[124]==.194f);
  auto beyond=classroom;
  beyond.max_x_m=.1061;
  assert(beyond.valid());
  assert(split_scan(field,beyond,true).obstacles.ranges[306]==.165f);
  // Near the 0-degree seam the last beam is the left neighbour only on a full scan.
  auto seam=raw;
  seam.angle_min=45*raw.angle_increment;
  seam.angle_max=seam.angle_min+359*raw.angle_increment;
  seam.ranges.assign(360,2.f);
  seam.ranges.front()=.161f;
  assert(std::isnan(split_scan(seam,model,true).obstacles.ranges.front()));
  seam.ranges.back()=.24f;
  assert(split_scan(seam,model,true).obstacles.ranges.front()==.161f);
  seam.ranges.resize(356);
  seam.angle_max=seam.angle_min+355*raw.angle_increment;
  assert(split_scan(seam,model,true).obstacles.ranges.front()==.161f);
  raw.ranges[45]=.1604f; // closer than the calculated surface
  assert(split_scan(raw,model,true).obstacles.ranges[45]==.1604f);
  raw.ranges.assign(360,0.f);
  raw.ranges[45]=.161f;
  raw.ranges[46]=.75f; // only a ray through the post remains
  try {split_scan(raw,model,true); assert(false);} catch(const std::invalid_argument &) {}
}
