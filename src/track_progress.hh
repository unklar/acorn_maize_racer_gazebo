#ifndef ACORN_TRACK_PROGRESS_HH_
#define ACORN_TRACK_PROGRESS_HH_

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

namespace acorn
{
/// \brief Follows a robot along the track centerline.
///
/// The centerline file has one "s x y" line per point.  Curvy tracks have
/// parts that lie close to each other (for example the two legs of a
/// hairpin), so the robot is only projected onto the centerline within a
/// small window around its last arc length.  The arc length is updated only
/// while the robot is inside the corridor between the maize borders.  Taking
/// a shortcut across the field to another part of the track therefore
/// gains no progress.
class TrackProgress
{
  public: struct Point
  {
    double s{0.0};
    double x{0.0};
    double y{0.0};
  };

  public: bool Load(const std::string &_file)
  {
    this->points.clear();
    std::ifstream stream(_file);
    if (!stream)
      return false;
    Point p;
    while (stream >> p.s >> p.x >> p.y)
      this->points.push_back(p);
    if (this->points.size() < 2)
    {
      this->points.clear();
      return false;
    }
    this->s = this->points.front().s;
    return true;
  }

  public: bool Valid() const
  {
    return this->points.size() >= 2;
  }

  /// \brief Update with a robot position.
  /// \param[in] _corridor Maximum distance from the centerline for the
  /// position to count as on the track.
  /// \return True if the arc length was updated.
  public: bool Update(double _x, double _y, double _corridor)
  {
    if (!this->Valid())
      return false;
    const double lo = this->s - this->window;
    const double hi = this->s + this->window;
    auto first = std::lower_bound(
        this->points.begin(), this->points.end(), lo,
        [](const Point &_p, double _v) { return _p.s < _v; });
    size_t i = first == this->points.begin()
        ? 0 : static_cast<size_t>(first - this->points.begin()) - 1;

    double bestDist2 = std::numeric_limits<double>::infinity();
    double bestS = this->s;
    for (; i + 1 < this->points.size() && this->points[i].s <= hi; ++i)
    {
      const auto &a = this->points[i];
      const auto &b = this->points[i + 1];
      const double vx = b.x - a.x;
      const double vy = b.y - a.y;
      const double len2 = vx * vx + vy * vy;
      double t = 0.0;
      if (len2 > 1e-12)
        t = std::clamp(((_x - a.x) * vx + (_y - a.y) * vy) / len2, 0.0, 1.0);
      const double dx = _x - (a.x + t * vx);
      const double dy = _y - (a.y + t * vy);
      const double d2 = dx * dx + dy * dy;
      if (d2 < bestDist2)
      {
        bestDist2 = d2;
        bestS = a.s + t * (b.s - a.s);
      }
    }
    this->lateral = std::sqrt(bestDist2);
    if (this->lateral > _corridor)
      return false;
    this->s = std::clamp(bestS, lo, hi);
    return true;
  }

  /// \brief Current arc length along the centerline (m).
  public: double S() const
  {
    return this->s;
  }

  /// \brief Distance to the centerline at the last update (m).
  public: double Lateral() const
  {
    return this->lateral;
  }

  /// \brief Search window around the last arc length (m).  Must stay well
  /// below the along-track distance between neighbouring parts of the track.
  public: void SetWindow(double _window)
  {
    this->window = std::max(1.0, _window);
  }

  private: std::vector<Point> points;
  private: double s{0.0};
  private: double lateral{0.0};
  private: double window{8.0};
};
}  // namespace acorn

#endif  // ACORN_TRACK_PROGRESS_HH_
