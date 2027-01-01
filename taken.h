// When each place of the floor he knows was taken, told from outside by what the sensor read. A place is as old as the
// reading that says it: one that comes among them at a picture with a new reading is of that picture, and one reading gives
// one place; the ground taken on assumption is as old as the first of the silent readings it takes; and where his feet stand
// they stand now; and what was among them before, and is again with no such reading, was given back: it is as old as it was.
struct Taken {
  struct Of {
    state::Footing::Spot spot;
    uint64_t at_us;
    bool in;
  };
  std::vector<Of> of;
  std::vector<uint64_t> steep_us;  // the new readings of the steepest look
  uint32_t pictures = 0;
  void look(const ExploreRig& r) {
    const map::Estimate& e = r.worker->estimate();
    if (e.pictures == pictures) return;
    pictures = e.pictures;
    const state::Body& b = r.mind.kilo().body;
    const uint64_t now = r.body.clock.t;
    if (e.heard.range_fresh && map::look_down(b.numbers, map::beam_down_deg(b, e.heard.how, e.heard.head)) == state::Footing::kLooks - 1) steep_us.push_back(now);
    const state::Footing& f = r.worker->gridded().footed.now;
    const size_t need = (size_t)b.numbers.loops.footing.assume_readings;
    const uint64_t silent_us = steep_us.size() >= need ? steep_us[steep_us.size() - need] : 0;
    const ModelNumbers& n = b.numbers;
    const double near = n.loops.footing.stood_mm + n.loops.footing.same_mm, c = std::cos(f.th), sn = std::sin(f.th);
    const auto under_him = [&](const state::Footing::Spot& s) {
      const double dx = s.x - f.x, dy = s.y - f.y, ahead = c * dx + sn * dy, left = c * dy - sn * dx;
      return s.kind == state::Footing::STOOD && ahead <= near && ahead >= -n.params.leg_lb_mm - near && std::fabs(left) <= n.params.leg_w_mm / 2.0 + near;
    };
    bool read = e.heard.range_fresh;  // (this picture's reading, until a place has been put down to it)
    std::vector<bool> has(of.size(), false);
    for (int i = 0; i < f.n; i++) {
      size_t k = 0;
      while (k < of.size() && std::memcmp(&of[k].spot, &f.spot[i], sizeof f.spot[i]) != 0) k++;
      if (k < of.size() && of[k].in) {
        has[k] = true;
        if (under_him(f.spot[i])) of[k].at_us = now;
        continue;
      }
      uint64_t at = k < of.size() ? of[k].at_us : now;
      if (f.spot[i].kind == state::Footing::ASSUMED) at = std::max(k < of.size() ? at : 0, silent_us);
      else if (f.spot[i].kind == state::Footing::HEARD && read) at = now, read = false;
      else if (under_him(f.spot[i])) at = now;
      if (k == of.size()) of.push_back({f.spot[i], at, true}), has.push_back(true);
      else of[k].at_us = at, of[k].in = has[k] = true;
    }
    for (size_t k = 0; k < of.size(); k++) of[k].in = has[k];
  }
  // Of the places he holds now, how many were taken before a moment.
  int before(uint64_t t_us) const {
    int old = 0;
    for (const Of& o : of) old += o.in && o.at_us < t_us;
    return old;
  }
};
