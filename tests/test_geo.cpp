#include <cmath>
#include <vector>

#include "doctest.h"
#include "te/geo.hpp"
#include "te/quadtree.hpp"
#include "te/timeseries.hpp"
#include "test_util.hpp"

using namespace te;
using namespace te::geo;

TEST_CASE("geo: distance and bearing against known values") {
    const LatLon hyderabad{17.3850, 78.4867};
    const LatLon bengaluru{12.9716, 77.5946};
    CHECK(distance_m(hyderabad, bengaluru) == doctest::Approx(499000.0).epsilon(0.01));  // ~499 km
    CHECK(distance_m(hyderabad, hyderabad) == doctest::Approx(0.0));
    CHECK(bearing_deg(LatLon{0, 0}, LatLon{1, 0}) == doctest::Approx(0.0));
    CHECK(bearing_deg(LatLon{0, 0}, LatLon{0, 1}) == doctest::Approx(90.0));
    CHECK(bearing_deg(LatLon{0, 0}, LatLon{-1, 0}) == doctest::Approx(180.0));
    CHECK(bearing_deg(LatLon{0, 0}, LatLon{0, -1}) == doctest::Approx(270.0));
    // one degree of latitude is ~111.2 km everywhere
    CHECK(distance_m(LatLon{17, 78}, LatLon{18, 78}) == doctest::Approx(111195.0).epsilon(0.001));
}

TEST_CASE("geo: destination inverts distance/bearing") {
    const LatLon origin{17.5110, 78.2752};
    for (double brg : {0.0, 37.0, 90.0, 181.5, 270.0, 359.0}) {
        const LatLon p = destination(origin, brg, 1500.0);
        CHECK(distance_m(origin, p) == doctest::Approx(1500.0).epsilon(1e-6));
        CHECK(wrap180(bearing_deg(origin, p) - brg) == doctest::Approx(0.0).epsilon(1e-3));
    }
}

TEST_CASE("geo: local tangent plane round trip and agreement with haversine") {
    const LatLon origin{17.5110, 78.2752};
    const LatLon p = destination(origin, 60.0, 800.0);
    const Vec2 local = to_local(origin, p);
    CHECK(std::hypot(local.x, local.y) == doctest::Approx(800.0).epsilon(1e-3));
    CHECK(local.x == doctest::Approx(800.0 * std::sin(60.0 * kDegToRad)).epsilon(1e-3));
    const LatLon back = from_local(origin, local);
    CHECK(back.lat == doctest::Approx(p.lat).epsilon(1e-9));
    CHECK(back.lon == doctest::Approx(p.lon).epsilon(1e-9));
}

TEST_CASE("geo: Web-Mercator tile maths") {
    const Vec2 origin = to_tile(LatLon{0, 0}, 1);  // the equator/prime-meridian crossing is the map centre
    CHECK(origin.x == doctest::Approx(1.0));
    CHECK(origin.y == doctest::Approx(1.0));
    const Vec2 nw = to_tile(LatLon{85.05112878, -180.0}, 3);
    CHECK(nw.x == doctest::Approx(0.0));
    CHECK(nw.y == doctest::Approx(0.0).epsilon(1e-6));
    const LatLon p{17.5110, 78.2752};
    const LatLon back = from_tile(to_tile(p, 16), 16);
    CHECK(back.lat == doctest::Approx(p.lat).epsilon(1e-9));
    CHECK(back.lon == doctest::Approx(p.lon).epsilon(1e-9));
    CHECK(meters_per_pixel(0.0, 0) == doctest::Approx(156543.03).epsilon(1e-6));  // the textbook zoom-0 resolution
    CHECK(wrap360(-10.0) == doctest::Approx(350.0));
    CHECK(wrap180(190.0) == doctest::Approx(-170.0));
}

TEST_CASE("geo: polygon area and point-in-polygon") {
    const LatLon o{17.5110, 78.2752};
    const std::vector<LatLon> square = {o, destination(o, 90, 100), destination(destination(o, 90, 100), 0, 100),
                                        destination(o, 0, 100)};
    CHECK(polygon_area_m2(square) == doctest::Approx(10000.0).epsilon(0.002));
    const std::vector<Vec2> poly = {{0, 0}, {10, 0}, {10, 10}, {5, 4}, {0, 10}};  // concave "M" shape
    CHECK(point_in_polygon(poly, Vec2{2, 2}));
    CHECK(point_in_polygon(poly, Vec2{8, 7}));
    CHECK_FALSE(point_in_polygon(poly, Vec2{5, 8}));   // inside the notch
    CHECK_FALSE(point_in_polygon(poly, Vec2{-1, 5}));
}

TEST_CASE("geo: Ramer-Douglas-Peucker simplification") {
    // A straight line with jitter below the tolerance collapses to its end points.
    std::vector<Vec2> line;
    testutil::Rng rng(3);
    for (int i = 0; i <= 1000; ++i) line.push_back(Vec2{static_cast<double>(i), (rng.below(100) / 100.0 - 0.5) * 0.2});
    const auto kept_line = simplify_rdp(line, 0.5);
    REQUIRE(kept_line.size() == 2);
    CHECK(kept_line.front() == 0);
    CHECK(kept_line.back() == 1000);

    // An L-shaped path keeps exactly its corner.
    std::vector<Vec2> corner;
    for (int i = 0; i <= 100; ++i) corner.push_back(Vec2{static_cast<double>(i), 0.0});
    for (int i = 1; i <= 100; ++i) corner.push_back(Vec2{100.0, static_cast<double>(i)});
    const auto kept_corner = simplify_rdp(corner, 0.5);
    REQUIRE(kept_corner.size() == 3);
    CHECK(kept_corner[1] == 100);

    // Every dropped point lies within the tolerance of the simplified path (the algorithm's guarantee).
    std::vector<Vec2> wiggle;
    for (int i = 0; i < 5000; ++i) wiggle.push_back(Vec2{i * 0.5, 30.0 * std::sin(i * 0.01) + 3.0 * std::sin(i * 0.37)});
    const double eps = 1.0;
    const auto kept = simplify_rdp(wiggle, eps);
    CHECK(kept.size() < wiggle.size() / 4);
    for (std::size_t k = 1; k < kept.size(); ++k) {
        const Vec2 a = wiggle[kept[k - 1]], b = wiggle[kept[k]];
        for (std::size_t i = kept[k - 1] + 1; i < kept[k]; ++i) {
            const double dx = b.x - a.x, dy = b.y - a.y;
            double t = ((wiggle[i].x - a.x) * dx + (wiggle[i].y - a.y) * dy) / (dx * dx + dy * dy);
            t = std::max(0.0, std::min(1.0, t));
            const double d = std::hypot(wiggle[i].x - (a.x + t * dx), wiggle[i].y - (a.y + t * dy));
            REQUIRE(d <= eps + 1e-9);
        }
    }
    CHECK(simplify_rdp({}, 1.0).empty());
    CHECK(simplify_rdp({Vec2{1, 1}}, 1.0).size() == 1);
}

TEST_CASE("geo: survey grid covers a rectangle with alternating passes") {
    const LatLon o{17.5110, 78.2752};
    // 200 m (east-west) x 100 m (north-south) field
    const LatLon se = destination(o, 90, 200);
    const std::vector<LatLon> field = {o, se, destination(se, 0, 100), destination(o, 0, 100)};
    SurveyParams params;
    params.spacing_m = 20.0;
    params.angle_deg = 90.0;  // passes run east-west
    const auto path = survey_grid(field, params);
    REQUIRE(path.size() == 10);  // 100 m / 20 m = 5 passes, two points each
    for (std::size_t i = 0; i + 1 < path.size(); i += 2) {
        CHECK(distance_m(path[i], path[i + 1]) == doctest::Approx(200.0).epsilon(0.01));  // full-width passes
    }
    for (std::size_t i = 1; i + 1 < path.size(); i += 2) {
        CHECK(distance_m(path[i], path[i + 1]) == doctest::Approx(20.0).epsilon(0.02));   // short hop to the next pass
    }
    // Boustrophedon: consecutive passes run in opposite directions.
    const double b0 = bearing_deg(path[0], path[1]);
    const double b1 = bearing_deg(path[2], path[3]);
    CHECK(std::fabs(wrap180(b0 - b1)) == doctest::Approx(180.0).epsilon(0.01));
    // Total length = 5 passes + 4 hops.
    CHECK(path_length_m(path) == doctest::Approx(5 * 200.0 + 4 * 20.0).epsilon(0.01));

    // A margin shortens every pass at both ends.
    params.margin_m = 10.0;
    const auto inset = survey_grid(field, params);
    REQUIRE(inset.size() == 10);
    CHECK(distance_m(inset[0], inset[1]) == doctest::Approx(180.0).epsilon(0.01));

    // Rotating the passes by 90 degrees gives ten shorter passes.
    params.margin_m = 0.0;
    params.angle_deg = 0.0;
    const auto ns = survey_grid(field, params);
    REQUIRE(ns.size() == 20);
    CHECK(distance_m(ns[0], ns[1]) == doctest::Approx(100.0).epsilon(0.01));
    CHECK(survey_grid({o, se}, params).empty());  // not a polygon
}

TEST_CASE("timeseries: RingHistory overwrites the oldest samples") {
    RingHistory<int> h(4);
    CHECK(h.empty());
    for (int i = 1; i <= 3; ++i) h.push(i);
    CHECK(h.size() == 3);
    CHECK(h[0] == 1);
    for (int i = 4; i <= 10; ++i) h.push(i);
    CHECK(h.size() == 4);
    CHECK(h[0] == 7);
    CHECK(h[3] == 10);
    CHECK(h.back() == 10);
    CHECK(h.to_vector() == std::vector<int>{7, 8, 9, 10});
}

TEST_CASE("timeseries: LTTB keeps the end points and the extremes") {
    std::vector<Sample> data;
    for (int i = 0; i < 10000; ++i) data.push_back(Sample{static_cast<double>(i), std::sin(i * 0.002)});
    data[4321].v = 50.0;   // a single-sample spike that naive every-n-th decimation would miss
    data[7777].v = -40.0;
    const auto out = lttb(data, 200);
    REQUIRE(out.size() == 200);
    CHECK(out.front().t == 0.0);
    CHECK(out.back().t == 9999.0);
    bool has_peak = false, has_trough = false, sorted = true;
    for (std::size_t i = 0; i < out.size(); ++i) {
        has_peak = has_peak || out[i].v == 50.0;
        has_trough = has_trough || out[i].v == -40.0;
        if (i > 0) sorted = sorted && out[i].t > out[i - 1].t;
    }
    CHECK(has_peak);
    CHECK(has_trough);
    CHECK(sorted);
    CHECK(lttb(data, 20000).size() == data.size());  // already small enough: unchanged
}

TEST_CASE("quadtree: range query and nearest neighbour agree with brute force") {
    testutil::Rng rng(99);
    const Rect bounds{0, 0, 1000, 1000};
    QuadTree<int> tree(bounds, 8);
    std::vector<QuadTree<int>::Item> all;
    for (int i = 0; i < 5000; ++i) {
        const double x = rng.below(1000000) / 1000.0, y = rng.below(1000000) / 1000.0;
        REQUIRE(tree.insert(x, y, i));
        all.push_back({x, y, i});
    }
    CHECK(tree.size() == 5000);
    CHECK_FALSE(tree.insert(-1.0, 5.0, -1));  // outside the bounds

    for (int q = 0; q < 50; ++q) {
        const double x0 = rng.below(900), y0 = rng.below(900);
        const Rect range{x0, y0, x0 + 50.0 + rng.below(100), y0 + 50.0 + rng.below(100)};
        std::vector<QuadTree<int>::Item> found;
        tree.query(range, found);
        std::size_t expected = 0;
        for (const auto& it : all) expected += range.contains(it.x, it.y) ? 1 : 0;
        REQUIRE(found.size() == expected);
        for (const auto& it : found) REQUIRE(range.contains(it.x, it.y));

        const double px = rng.below(1000), py = rng.below(1000);
        double best = 1e18;
        for (const auto& it : all) best = std::min(best, std::hypot(it.x - px, it.y - py));
        const auto* near = tree.nearest(px, py);
        REQUIRE(near != nullptr);
        REQUIRE(std::hypot(near->x - px, near->y - py) == doctest::Approx(best));
    }
    CHECK(tree.nearest(500, 500, 1e-9) == nullptr);  // nothing within a vanishing radius
    tree.clear();
    CHECK(tree.size() == 0);
    CHECK(tree.nearest(500, 500) == nullptr);
}
