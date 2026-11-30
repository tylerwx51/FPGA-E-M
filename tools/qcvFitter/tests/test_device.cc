// Device model over Mistral: site counts of the 5CSEBA6, node and port names
// against Mistral's own, block port lookups, package pins.
#include "check.h"
#include "device/device.h"
#include "formats/common.h"
#include "util/text.h"

using namespace qcv;

int main() {
  Timer t;
  Device d;
  printf("  model loaded in %.2f s, %d x %d tiles\n", t.secs(), d.width(), d.height());

  // Datasheet figures for the 5CSEBA6: 41,910 ALMs (4,191 LABs, MLABs
  // included), 553 M10K, 112 DSP blocks.
  size_t labs = d.tiles(CV::LAB).size(), mlabs = d.tiles(CV::MLAB).size();
  printf("  LAB %zu, MLAB %zu, M10K %zu, DSP %zu, GPIO pads %zu, FPLL %zu\n", labs, mlabs, d.tiles(CV::M10K).size(),
         d.tiles(CV::DSP).size(), d.sites(CV::GPIO).size(), d.tiles(CV::FPLL).size());
  CHECK_EQ(labs + mlabs, size_t(4191));
  CHECK_EQ(d.tiles(CV::M10K).size(), size_t(553));
  CHECK_EQ(d.tiles(CV::DSP).size(), size_t(112));
  CHECK_EQ(d.sites(CV::LAB).size(), labs * ALMS_PER_LAB);
  CHECK_EQ(d.sites(CV::MLAB).size(), mlabs * ALMS_PER_LAB);
  CHECK(d.sites(CV::GPIO).size() > 100);
  CHECK(!d.tiles(CV::FPLL).empty());
  CHECK(!d.tiles(CV::HPS_BOOT).empty());

  // Sites.
  const Site lab0 = d.sites(CV::LAB)[0];
  CHECK(d.site_exists(lab0));
  CHECK(!d.site_exists({CV::LAB, lab0.x, lab0.y, 10}));
  CHECK(!d.is_mlab(lab0.x, lab0.y));
  const Site ml0 = d.sites(CV::MLAB)[0];
  CHECK(d.is_mlab(ml0.x, ml0.y));

  // Ports: the routing node behind ALM 3 input A of a LAB, and back.
  Site s3 = lab0;
  s3.z = 3;
  PortRef a;
  CHECK(parse_port("A", a));
  rnode_t rn = d.port_rnode(s3, a);
  CHECK(rn != 0);
  CHECK_EQ(d.rnode_port(rn), d.pnode(s3, a));
  PortRef datain;
  CHECK(parse_port("DATAIN.0", datain));
  CHECK(d.port_rnode(lab0, datain, false) != 0);
  const auto &ports = d.block_ports(CV::LAB, lab0.x, lab0.y);
  CHECK(ports.size() > 60);
  bool found = false;
  for (auto &p : ports)
    found |= p.first == d.pnode(s3, a) && p.second == rn;
  CHECK(found);
  // The pnode text form parses back to the same pnode, absolute and relative.
  PortNode pn = PortNode::from(d.pnode(s3, a));
  PortNode back;
  CHECK(parse_portnode(portnode_name(pn), back) && back.pnode() == d.pnode(s3, a));
  CHECK_EQ(PortNode::from(d.pnode(s3, a), lab0.x, lab0.y).pnode(lab0.x, lab0.y), d.pnode(s3, a));

  // Every routing node: our text form round-trips and matches Mistral's rn2s
  // up to the zero padding.
  size_t n = 0, bad = 0;
  for (const auto &r : d.cv().rnodes()) {
    rnode_t id = r.id();
    rnode_t p = 0;
    if (!parse_rnode(rnode_name(id), p) || p != id)
      bad++;
    if ((n % 5000) == 0) { // padded Mistral form, sampled
      rnode_t q = 0;
      if (!parse_rnode(CV::rn2s(id), q) || q != id)
        bad++;
    }
    n++;
  }
  printf("  %zu routing nodes, %zu name round-trip failures\n", n, bad);
  CHECK(n > 1000000);
  CHECK_EQ(bad, size_t(0));

  // Package pins.
  Site ps;
  CHECK(d.pin("PIN_V11") != nullptr);
  CHECK(d.pin("V11") == d.pin("PIN_V11"));
  CHECK(d.pin("PIN_ZZ99") == nullptr);
  CHECK(d.pin_site("PIN_V11", ps));
  CHECK(ps.bt == CV::GPIO && d.site_exists(ps));
  printf("  PIN_V11 -> %s\n", site_name(ps).c_str());
  return check_result("device");
}
