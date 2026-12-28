// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 Takuma Hayashi
//
// This file is part of ZenSim.
//
// This program is free software: you can redistribute it and/or modify it under the terms of the GNU Affero
// General Public License as published by the Free Software Foundation; either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
// implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU Affero General Public
// License for more details.
//
// You should have received a copy of the GNU Affero General Public License along with this program. If not, see
// <https://www.gnu.org/licenses/>.

// The MuJoCo plugin `zensim.magnets`: the forces between permanent magnets, as passive forces
// (qfrc_passive), worked out again whenever MuJoCo works out the forces.
//
// A magnet is a site of the model: a cylinder, or a box, magnetised along its z axis (N toward +z). The
// plugin is one instance for the whole model:
//
//   <extension>
//     <plugin plugin="zensim.magnets">
//       <instance name="magnets">
//         <config key="softening" value="2e-7"/>
//         <config key="sources" value="table_magnet 1.18 0.04 12 4; rotor_magnet 1.18 0.03 7"/>
//         <config key="items" value="item:tile:* 1.18 0.02 6 2"/>
//       </instance>
//     </plugin>
//   </extension>
//
//   sources    the magnets that act on the items and feel nothing themselves
//   items      the magnets that act on each other too, and feel both: the force goes to the site's body
//   softening  added to the square of the distance of two charges (m^2)
//   max_force  a pair's largest force, as a multiple of the item's weight (of the lighter of two);
//              none, or left out: no limit
//   threads    how many work on the items in parallel (1 when left out)
//
// An entry of `sources` and `items` is `<site> <remanence T> <range m> <points> [<rings>]`, entries separated
// by `;`. The site is a name, or the beginning of names with a `*` after it. For a cylinder, points is
// how many are on a circle and rings how many circles (1 when left out); for a box, points is how many are
// along each side. A site whose first user number (site_user) is 0 is off: it neither acts nor feels.
//
// Charge model: each end face carries the magnetic charge Br x face area / mu0 (N face +, S face -). A
// cylinder's is at the face's centre (1/3 of it) and on a circle at 0.7 x the radius (2/3), or with 2
// rings or more spread evenly over the face (close to it the first gives far too much force); a
// box's at the middles of points x points equal cells of the face. Two charges push apart (like) or
// pull together (unlike) with mu0 q1 q2 / (4 pi r^2), r^2 with the softening added, so that points
// that come close stay finite. A source acts on an item within the source's range, two items within the larger
// of theirs, between the magnets' centres.

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

// On x86-64 the loop over the charges is compiled for AVX2 as well, chosen by the CPU as the library loads
#if defined(__x86_64__) && defined(__GNUC__) && !defined(__clang__)
#define VECTORISED __attribute__((target_clones("arch=x86-64-v3", "default")))
#else
#define VECTORISED
#endif

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMu0 = 4e-7 * kPi;
constexpr double kG = 9.81;  // max_force: the weight is on earth, whatever the model's gravity

struct Magnet {
  int site, body;
  bool feels;       // an item
  double strength;  // Br x face area
  double range;
  double cap;       // N: a pair's largest force on it
  int first, count;  // its charges in Magnets::local
};

struct Entry {
  std::string site;
  bool prefix;
  double remanence, range;
  int points, rings;
  bool used = false;
};

struct Charges {  // side by side, for the compiler to vectorise the loop over them
  std::vector<double> x, y, z, w;

  void add(double px, double py, double pz, double weight) {
    x.push_back(px);
    y.push_back(py);
    z.push_back(pz);
    w.push_back(weight);
  }
};

double number(const std::string& text, const std::string& what) {
  char* end = nullptr;
  double v = std::strtod(text.c_str(), &end);
  if (text.empty() || *end || !std::isfinite(v)) throw std::runtime_error(what + ": not a number: '" + text + "'");
  return v;
}

int count(const std::string& text, const std::string& what, int least) {
  double v = number(text, what);
  if (v != std::floor(v) || v < least || v > 1000)
    throw std::runtime_error(what + ": must be a whole number from " + std::to_string(least) + " to 1000, not " + text);
  return static_cast<int>(v);
}

std::string attribute(const mjModel* m, int instance, const char* key) {
  const char* v = mj_getPluginConfig(m, instance, key);
  return v ? v : "";
}

std::vector<Entry> entries(const std::string& text, const std::string& key) {
  std::vector<Entry> out;
  std::istringstream list(text);
  for (std::string item; std::getline(list, item, ';');) {
    std::istringstream words(item);
    std::vector<std::string> w;
    for (std::string s; words >> s;) w.push_back(s);
    if (w.empty()) continue;
    std::string where = key + ": " + w[0];
    if (w.size() < 4 || w.size() > 5)
      throw std::runtime_error(where + ": must be <site> <remanence> <range> <points> [<rings>]");
    Entry e;
    e.prefix = w[0].back() == '*';
    e.site = e.prefix ? w[0].substr(0, w[0].size() - 1) : w[0];
    e.remanence = number(w[1], where + " remanence");
    e.range = number(w[2], where + " range");
    if (e.remanence <= 0 || e.range <= 0) throw std::runtime_error(where + ": remanence and range must be above 0");
    e.points = count(w[3], where + " points", 1);
    e.rings = w.size() > 4 ? count(w[4], where + " rings", 1) : 0;
    out.push_back(e);
  }
  return out;
}

class Magnets {
 public:
  Magnets(const mjModel* m, int instance) {
    std::string s = attribute(m, instance, "softening");
    softening_ = s.empty() ? 0.0 : number(s, "softening");
    if (softening_ < 0) throw std::runtime_error("softening must not be below 0");
    s = attribute(m, instance, "max_force");
    double max_force = s.empty() || s == "none" ? std::numeric_limits<double>::infinity() : number(s, "max_force");
    if (max_force <= 0) throw std::runtime_error("max_force must be above 0");
    s = attribute(m, instance, "threads");
    threads_ = s.empty() ? 1 : count(s, "threads", 1);

    std::vector<Entry> lists[2] = {entries(attribute(m, instance, "sources"), "sources"),
                                   entries(attribute(m, instance, "items"), "items")};
    for (int site = 0; site < m->nsite; site++) {
      const char* id = mj_id2name(m, mjOBJ_SITE, site);
      std::string name = id ? id : "";
      const Entry* found = nullptr;
      for (int items = 0; items < 2; items++) {
        for (Entry& e : lists[items]) {
          if (name.empty() || !(e.prefix ? name.compare(0, e.site.size(), e.site) == 0 : name == e.site)) continue;
          if (found) throw std::runtime_error("site " + name + ": more than one entry matches it");
          found = &e;
          e.used = true;
          add(m, site, name, e, items == 1, max_force);
        }
      }
    }
    for (const auto& list : lists)
      for (const Entry& e : list)
        if (!e.used) throw std::runtime_error("no site " + e.site + (e.prefix ? "*" : ""));

    world_.x.resize(local_.x.size());
    world_.y.resize(local_.x.size());
    world_.z.resize(local_.x.size());
    world_.w = local_.w;
    wrench_.resize(6 * magnets_.size());
  }

  void compute(const mjModel* m, mjData* d) {
    on_.clear();
    items_.clear();
    for (int i = 0; i < static_cast<int>(magnets_.size()); i++) {
      if (m->nuser_site > 0 && m->site_user[m->nuser_site * magnets_[i].site] == 0) continue;
      on_.push_back(i);
      if (magnets_[i].feels) items_.push_back(i);
    }
    if (items_.empty()) return;
    for (int i : on_) place(d, magnets_[i]);

    // Each item on a thread of its own: a pair of items is worked out from both sides, each side
    // adding only to its own item, so the result does not depend on the threads
    const int n = static_cast<int>(items_.size());
#pragma omp parallel for schedule(dynamic, 4) num_threads(threads_) if (threads_ > 1 && n > 8)
    for (int k = 0; k < n; k++) pull(d, items_[k]);

    for (int i : items_) {
      const Magnet& a = magnets_[i];
      mj_applyFT(m, d, &wrench_[6 * i], &wrench_[6 * i + 3], d->xipos + 3 * a.body, a.body, d->qfrc_passive);
    }
  }

 private:
  void add(const mjModel* m, int site, const std::string& name, const Entry& e, bool feels, double max_force) {
    Magnet a;
    a.site = site;
    a.body = m->site_bodyid[site];
    a.feels = feels;
    a.range = e.range;
    a.cap = max_force * m->body_mass[a.body] * kG;
    a.first = static_cast<int>(local_.x.size());
    const double* size = m->site_size + 3 * site;
    if (feels && (a.body == 0 || m->body_mass[a.body] <= 0))
      throw std::runtime_error("items: site " + name + " is not on a body with a mass");
    if (m->site_type[site] == mjGEOM_CYLINDER) {
      double radius = size[0], half = size[1];
      a.strength = e.remanence * kPi * radius * radius;
      cylinder(radius, half, e.points, std::max(e.rings, 1));
    } else if (m->site_type[site] == mjGEOM_BOX) {
      if (e.rings) throw std::runtime_error("site " + name + ": rings is for a cylinder, and it is a box");
      a.strength = e.remanence * 4 * size[0] * size[1];
      box(size, e.points);
    } else {
      throw std::runtime_error("site " + name + ": a magnet must be a cylinder or a box");
    }
    a.count = static_cast<int>(local_.x.size()) - a.first;
    magnets_.push_back(a);
  }

  void cylinder(double radius, double half, int points, int rings) {
    for (int sign : {1, -1}) {
      if (rings == 1) {
        local_.add(0, 0, sign * half, sign / 3.0);
        for (int k = 0; k < points; k++) {
          double angle = 2 * kPi * k / points;
          local_.add(0.7 * radius * std::cos(angle), 0.7 * radius * std::sin(angle), sign * half, sign * 2 / 3.0 / points);
        }
        continue;
      }
      // rings of equal width, each with its points at its middle radius sharing the charge of its
      // area, turned half a point from ring to ring
      for (int j = 0; j < rings; j++) {
        double r = radius * (j + 0.5) / rings;
        for (int k = 0; k < points; k++) {
          double angle = 2 * kPi * (k + 0.5 * (j % 2)) / points;
          local_.add(r * std::cos(angle), r * std::sin(angle), sign * half,
                     sign * (2.0 * j + 1) / (static_cast<double>(rings) * rings) / points);
        }
      }
    }
  }

  void box(const double* half, int points) {
    for (int sign : {1, -1})
      for (int i = 0; i < points; i++)
        for (int j = 0; j < points; j++)
          local_.add(half[0] * ((i + 0.5) / points * 2 - 1), half[1] * ((j + 0.5) / points * 2 - 1), sign * half[2],
                     static_cast<double>(sign) / (static_cast<double>(points) * points));
  }

  void place(const mjData* d, const Magnet& a) {
    const double* p = d->site_xpos + 3 * a.site;
    const double* r = d->site_xmat + 9 * a.site;
    for (int i = a.first; i < a.first + a.count; i++) {
      double x = local_.x[i], y = local_.y[i], z = local_.z[i];
      world_.x[i] = p[0] + r[0] * x + r[1] * y + r[2] * z;
      world_.y[i] = p[1] + r[3] * x + r[4] * y + r[5] * z;
      world_.z[i] = p[2] + r[6] * x + r[7] * y + r[8] * z;
    }
  }

  // The force and the torque about its body's centre of mass on the item `i`, to wrench_
  void pull(const mjData* d, int i) {
    const Magnet& a = magnets_[i];
    const double* at = d->site_xpos + 3 * a.site;
    double* out = &wrench_[6 * i];
    std::fill(out, out + 6, 0.0);
    for (int j : on_) {
      const Magnet& b = magnets_[j];
      if (b.body == a.body) continue;
      const double* other = d->site_xpos + 3 * b.site;
      double dx = at[0] - other[0], dy = at[1] - other[1], dz = at[2] - other[2];
      double range = b.feels ? std::max(a.range, b.range) : b.range;
      if (dx * dx + dy * dy + dz * dz >= range * range) continue;
      add_pair(d->xipos + 3 * a.body, a, b, b.feels ? std::min(a.cap, b.cap) : a.cap, out);
    }
  }

  VECTORISED void add_pair(const double* com, const Magnet& a, const Magnet& b, double cap, double* out) const {
    const double k = a.strength * b.strength / (4 * kPi * kMu0), soft = softening_;
    const double *x = &world_.x[b.first], *y = &world_.y[b.first], *z = &world_.z[b.first], *w = &world_.w[b.first];
    double f[3] = {0, 0, 0}, t[3] = {0, 0, 0};
    for (int p = a.first; p < a.first + a.count; p++) {
      const double px = world_.x[p], py = world_.y[p], pz = world_.z[p];
      double gx = 0, gy = 0, gz = 0;
#pragma omp simd reduction(+ : gx, gy, gz)
      for (int q = 0; q < b.count; q++) {
        double rx = px - x[q], ry = py - y[q], rz = pz - z[q];
        double r2 = rx * rx + ry * ry + rz * rz + soft;
        double g = w[q] / (r2 * std::sqrt(r2));
        gx += g * rx;
        gy += g * ry;
        gz += g * rz;
      }
      double s = k * world_.w[p];
      gx *= s;
      gy *= s;
      gz *= s;
      f[0] += gx;
      f[1] += gy;
      f[2] += gz;
      double ax = px - com[0], ay = py - com[1], az = pz - com[2];
      t[0] += ay * gz - az * gy;
      t[1] += az * gx - ax * gz;
      t[2] += ax * gy - ay * gx;
    }
    double size = std::sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
    double scale = size > cap ? cap / size : 1.0;
    for (int c = 0; c < 3; c++) {
      out[c] += scale * f[c];
      out[3 + c] += scale * t[c];
    }
  }

  double softening_;
  int threads_;
  std::vector<Magnet> magnets_;
  Charges local_, world_;       // the charges of all the magnets, in their sites' frames and in the world
  std::vector<int> on_, items_;  // the magnets that are on, and the items among them
  std::vector<double> wrench_;
};

int init(const mjModel* m, mjData* d, int instance) {
  try {
    d->plugin_data[instance] = reinterpret_cast<uintptr_t>(new Magnets(m, instance));
    return 0;
  } catch (const std::exception& e) {
    mju_warning("zensim.magnets: %s", e.what());
    return -1;
  }
}

void destroy(mjData* d, int instance) {
  delete reinterpret_cast<Magnets*>(d->plugin_data[instance]);
  d->plugin_data[instance] = 0;
}

void compute(const mjModel* m, mjData* d, int instance, int) {
  reinterpret_cast<Magnets*>(d->plugin_data[instance])->compute(m, d);
}

}  // namespace

mjPLUGIN_LIB_INIT(zensim_magnets) {
  static const char* attributes[] = {"softening", "max_force", "threads", "sources", "items"};
  mjpPlugin plugin;
  mjp_defaultPlugin(&plugin);
  plugin.name = "zensim.magnets";
  plugin.capabilityflags = mjPLUGIN_PASSIVE;
  plugin.nattribute = sizeof(attributes) / sizeof(attributes[0]);
  plugin.attributes = attributes;
  plugin.nstate = [](const mjModel*, int) { return 0; };
  plugin.init = init;
  plugin.destroy = destroy;
  plugin.reset = [](const mjModel*, mjtNum*, void*, int) {};
  plugin.compute = compute;
  mjp_registerPlugin(&plugin);
}
