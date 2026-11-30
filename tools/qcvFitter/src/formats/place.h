// Placement (.place): object -> site, possibly partial, possibly relative to
// a tile origin, with region constraints and boundary pins.
//
//   obj NAME SITE|- [L] [region=R]
//
// NAME is a .pack object (ALM or block; chain and lab members are placed as
// their ALMs). SITE is "BT.x.y.z" (see device.h). "-" = not placed yet; L =
// locked (the placer must not move it).
#pragma once

#include "formats/common.h"

#include <string>
#include <vector>

namespace qcv {

struct Placement {
  std::string obj;
  bool placed = false;
  Site site;          // as written (relative when the header says origin rel)
  bool locked = false;
  std::string region; // "" = Constraints::default_region (if any)
};

struct PlaceFile {
  Header header;
  Constraints constraints;
  std::vector<Placement> objs;

  // Translates every placed site and boundary-pin node by (dx, dy), e.g.
  // relative -> absolute with the tile origin, or the reverse with -origin.
  // Region rectangles move too.
  void translate(int dx, int dy);
  // Lookup by object name (builds an index on first use).
  const Placement *find(const std::string &obj) const;

private:
  mutable std::vector<std::pair<std::string, size_t>> index_;
};

PlaceFile read_place(const std::string &path);
PlaceFile parse_place(std::string_view text, const std::string &file);
std::string write_place(const PlaceFile &p);

} // namespace qcv
