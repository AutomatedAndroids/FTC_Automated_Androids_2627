package org.firstinspires.ftc.teamcode.pedro;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Plans straight-line routes around the field's fixed obstacles, keeping the robot's edge at least
 * CLEARANCE inches away from them. Pure geometry (no hardware), so routes can be checked offline.
 *
 * Route shape: start -> N1 -> ... -> Nk -> goal.
 *  - start -> N1 holds the start heading (no turning near whatever the robot is parked next to).
 *  - N1 ... Nk is open field: the robot may turn here, so it's checked against the robot's full
 *    turning circle.
 *  - Nk -> goal holds the goal heading.
 * If the start or goal pose itself is closer than CLEARANCE to an obstacle (e.g. a shoot spot
 * placed tight against a field element), that leg may get as close to that obstacle as the pose
 * itself is, but no closer, so the exact pose can still be reached.
 *
 * Coordinates are Pedro field inches, headings radians.
 */
public class FieldNavigator {

    public static final double FIELD_SIZE = 141.5;
    public static final double ROBOT_LENGTH = 18.0; // front to back
    public static final double ROBOT_WIDTH = 17.0;  // side to side
    public static final double CLEARANCE = 2.0;

    // Radius swept by the robot's corners while turning, plus clearance.
    static final double TURN_RADIUS =
            Math.hypot(ROBOT_LENGTH / 2, ROBOT_WIDTH / 2) + CLEARANCE;
    // Waypoints sit this far outside the inflated obstacle corners so straight legs between them
    // don't graze the inflated boundary.
    static final double NODE_EPSILON = 0.5;
    // Spacing of the clearance checks along fixed-heading legs.
    static final double LEG_STEP = 0.25;

    /** Obstacle bounding boxes {minX, minY, maxX, maxY}, from the measured corner lists. */
    public static final double[][] OBSTACLES = {
            box(45.75, 50.75, 45.75, 91.75, 47.75, 90.75, 47.75, 50.75),
            box(95.75, 50.75, 93.75, 50.75, 95.75, 91.75, 93.75, 91.75),
            box(90.75, 0.00, 97.75, 0.00, 97.75, 3.75, 90.75, 3.75),
            box(141.50, 91.75, 137.75, 91.75, 137.75, 97.75, 140.75, 98.75),
            box(49.75, 140.75, 49.75, 137.75, 43.75, 140.75, 42.75, 138.75),
            box(0.00, 43.75, 3.75, 43.75, 3.75, 50.75, 0.00, 50.75),
    };

    /**
     * Returns the route as a list of {x, y} points from start to goal (inclusive), or null if no
     * safe route exists.
     */
    public static List<double[]> plan(double sx, double sy, double sh,
                                      double gx, double gy, double gh) {
        List<double[]> nodes = new ArrayList<>();
        nodes.add(new double[]{sx, sy});
        nodes.add(new double[]{gx, gy});
        for (double[] o : OBSTACLES) {
            double r = TURN_RADIUS + NODE_EPSILON;
            addNode(nodes, o[0] - r, o[1] - r);
            addNode(nodes, o[0] - r, o[3] + r);
            addNode(nodes, o[2] + r, o[1] - r);
            addNode(nodes, o[2] + r, o[3] + r);
        }

        int n = nodes.size();
        final int START = 0, GOAL = 1;
        double[] dist = new double[n];
        int[] prev = new int[n];
        boolean[] done = new boolean[n];
        Arrays.fill(dist, Double.POSITIVE_INFINITY);
        Arrays.fill(prev, -1);
        dist[START] = 0;

        // Dijkstra; the graph is tiny (~26 nodes) so the O(n^2) version is fine.
        for (int iter = 0; iter < n; iter++) {
            int u = -1;
            for (int i = 0; i < n; i++) {
                if (!done[i] && (u == -1 || dist[i] < dist[u])) u = i;
            }
            if (u == -1 || Double.isInfinite(dist[u])) break;
            if (u == GOAL) break;
            done[u] = true;

            for (int v = 0; v < n; v++) {
                if (done[v] || v == u || v == START) continue;
                double[] a = nodes.get(u), b = nodes.get(v);
                if (!edgeClear(u, v, a, b, sx, sy, sh, gx, gy, gh)) continue;
                double d = dist[u] + Math.hypot(b[0] - a[0], b[1] - a[1]);
                if (d < dist[v]) {
                    dist[v] = d;
                    prev[v] = u;
                }
            }
        }

        if (Double.isInfinite(dist[GOAL])) return null;
        List<double[]> route = new ArrayList<>();
        for (int i = GOAL; i != -1; i = prev[i]) route.add(nodes.get(i));
        Collections.reverse(route);
        return route;
    }

    private static boolean edgeClear(int u, int v, double[] a, double[] b,
                                     double sx, double sy, double sh,
                                     double gx, double gy, double gh) {
        boolean fromStart = u == 0, toGoal = v == 1;
        if (fromStart && toGoal) {
            // Direct start -> goal leg: only without a real turn, since both ends may be tight.
            if (Math.abs(angleDiff(sh, gh)) > Math.toRadians(5)) return false;
            return legClear(a, b, sh, sx, sy, true) && legClear(a, b, gh, gx, gy, false);
        }
        if (fromStart) return legClear(a, b, sh, sx, sy, true);
        if (toGoal) return legClear(a, b, gh, gx, gy, false);
        for (double[] o : OBSTACLES) {
            if (segmentHitsBox(a, b, o, TURN_RADIUS, TURN_RADIUS)) return false;
        }
        return true;
    }

    /**
     * Checks a leg driven at a fixed heading against every obstacle using the robot's exact
     * (rotated) outline, stepping along the leg. (px, py) is the start/goal pose on this leg:
     * obstacles it is already within CLEARANCE of are checked with zero clearance instead.
     */
    private static boolean legClear(double[] a, double[] b, double heading,
                                    double px, double py, boolean isStart) {
        int steps = (int) Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) / LEG_STEP);
        for (double[] o : OBSTACLES) {
            // Never closer than CLEARANCE, or than the start/goal pose itself already is.
            double atPose = robotBoxDistance(px, py, heading, o);
            // Odometry says the robot already overlaps this obstacle: let it drive out.
            if (isStart && atPose < 0) continue;
            double margin = Math.min(CLEARANCE, atPose);
            for (int i = 0; i <= steps; i++) {
                double t = steps == 0 ? 0 : (double) i / steps;
                double x = a[0] + t * (b[0] - a[0]), y = a[1] + t * (b[1] - a[1]);
                double gap = robotBoxDistance(x, y, heading, o);
                if (gap < 0 || gap < margin - 1e-6) return false;
            }
        }
        return true;
    }

    /** Gap in inches between the robot's outline at (x, y, heading) and box o; -1 if overlapping. */
    static double robotBoxDistance(double x, double y, double heading, double[] o) {
        double c = Math.cos(heading), s = Math.sin(heading);
        double hl = ROBOT_LENGTH / 2, hw = ROBOT_WIDTH / 2;
        double[][] robot = {
                {x + c * hl - s * hw, y + s * hl + c * hw},
                {x - c * hl - s * hw, y - s * hl + c * hw},
                {x - c * hl + s * hw, y - s * hl - c * hw},
                {x + c * hl + s * hw, y + s * hl - c * hw},
        };
        double[][] box = {{o[0], o[1]}, {o[2], o[1]}, {o[2], o[3]}, {o[0], o[3]}};
        if (convexOverlap(robot, box)) return -1;
        double best = Double.POSITIVE_INFINITY;
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                best = Math.min(best, segmentDistance(robot[i], robot[(i + 1) % 4], box[j], box[(j + 1) % 4]));
            }
        }
        return best;
    }

    /** Separating-axis test for two convex quadrilaterals. */
    private static boolean convexOverlap(double[][] p, double[][] q) {
        for (double[][] poly : new double[][][]{p, q}) {
            for (int i = 0; i < 4; i++) {
                double nx = poly[i][1] - poly[(i + 1) % 4][1];
                double ny = poly[(i + 1) % 4][0] - poly[i][0];
                double pMin = Double.POSITIVE_INFINITY, pMax = Double.NEGATIVE_INFINITY;
                double qMin = Double.POSITIVE_INFINITY, qMax = Double.NEGATIVE_INFINITY;
                for (double[] v : p) {
                    double d = v[0] * nx + v[1] * ny;
                    pMin = Math.min(pMin, d);
                    pMax = Math.max(pMax, d);
                }
                for (double[] v : q) {
                    double d = v[0] * nx + v[1] * ny;
                    qMin = Math.min(qMin, d);
                    qMax = Math.max(qMax, d);
                }
                if (pMax < qMin || qMax < pMin) return false;
            }
        }
        return true;
    }

    private static double segmentDistance(double[] a, double[] b, double[] c, double[] d) {
        return Math.min(Math.min(pointSegmentDistance(a, c, d), pointSegmentDistance(b, c, d)),
                Math.min(pointSegmentDistance(c, a, b), pointSegmentDistance(d, a, b)));
    }

    private static double pointSegmentDistance(double[] p, double[] a, double[] b) {
        double dx = b[0] - a[0], dy = b[1] - a[1];
        double t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy);
        t = Math.max(0, Math.min(1, t));
        return Math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy);
    }

    private static void addNode(List<double[]> nodes, double x, double y) {
        if (x < TURN_RADIUS || x > FIELD_SIZE - TURN_RADIUS) return;
        if (y < TURN_RADIUS || y > FIELD_SIZE - TURN_RADIUS) return;
        for (double[] o : OBSTACLES) {
            if (pointInBox(x, y, o, TURN_RADIUS, TURN_RADIUS)) return;
        }
        nodes.add(new double[]{x, y});
    }

    /** True if the segment a-b passes through the open interior of box o grown by (ex, ey). */
    static boolean segmentHitsBox(double[] a, double[] b, double[] o, double ex, double ey) {
        double minX = o[0] - ex, minY = o[1] - ey, maxX = o[2] + ex, maxY = o[3] + ey;
        double dx = b[0] - a[0], dy = b[1] - a[1];
        double t0 = 0, t1 = 1;
        double[] p = {-dx, dx, -dy, dy};
        double[] q = {a[0] - minX, maxX - a[0], a[1] - minY, maxY - a[1]};
        for (int i = 0; i < 4; i++) {
            if (Math.abs(p[i]) < 1e-12) {
                if (q[i] <= 1e-9) return false; // parallel and outside (or on) this edge
            } else {
                double t = q[i] / p[i];
                if (p[i] < 0) t0 = Math.max(t0, t);
                else t1 = Math.min(t1, t);
            }
        }
        return t1 - t0 > 1e-9;
    }

    static boolean pointInBox(double x, double y, double[] o, double ex, double ey) {
        return x > o[0] - ex && x < o[2] + ex && y > o[1] - ey && y < o[3] + ey;
    }

    /** Smallest signed difference b - a, in (-pi, pi]. */
    public static double angleDiff(double a, double b) {
        double d = (b - a) % (2 * Math.PI);
        if (d > Math.PI) d -= 2 * Math.PI;
        if (d <= -Math.PI) d += 2 * Math.PI;
        return d;
    }

    private static double[] box(double... corners) {
        double minX = Double.POSITIVE_INFINITY, minY = Double.POSITIVE_INFINITY;
        double maxX = Double.NEGATIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < corners.length; i += 2) {
            minX = Math.min(minX, corners[i]);
            maxX = Math.max(maxX, corners[i]);
            minY = Math.min(minY, corners[i + 1]);
            maxY = Math.max(maxY, corners[i + 1]);
        }
        return new double[]{minX, minY, maxX, maxY};
    }
}
