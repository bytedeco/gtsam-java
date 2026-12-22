import org.bytedeco.gtsam.BetweenFactorPose2;
import org.bytedeco.gtsam.Isotropic;
import org.bytedeco.gtsam.LevenbergMarquardtOptimizer;
import org.bytedeco.gtsam.NonlinearFactorGraph;
import org.bytedeco.gtsam.Pose2;
import org.bytedeco.gtsam.PriorFactorPose2;
import org.bytedeco.gtsam.Values;

import static org.bytedeco.gtsam.global.gtsam.*;

/**
 * A 2D pose-graph SLAM verification and benchmark, built on the GTSAM
 * JavaCPP bindings.
 *
 * <p>The scene is a robot that drives around a square loop and comes
 * back to where it started.  The robot's odometer gives the relative
 * motion between two consecutive poses, and the loop closure gives
 * the relative motion between the last pose and the first one.  The
 * odometry drifts, so the trajectory that the odometry alone
 * describes does not close -- and neither does the one that is built
 * from it.  The optimiser pulls the trajectory back into shape.
 *
 * <p>Three things are measured:
 *
 * <ul>
 *   <li>the error of the graph before and after the optimisation,</li>
 *   <li>the number of iterations the optimiser needs, and</li>
 *   <li>the wall-clock time of the optimisation, which is the number
 *       that matters for a SLAM back-end that has to run in a loop.
 *       The optimisation is repeated a number of times, so that the
 *       figure is a median rather than a single lucky run.</li>
 * </ul>
 *
 * <p>The optimised trajectory is written out as an SVG, so that it can
 * be looked at.
 */
public class GtsamPoseGraphSlamDemo {

    /** The number of poses of the trajectory.
     *
     * The robot drives around a square of four metres a side, so the
     * perimeter is sixteen metres.  With a step of four tenths of a
     * metre there are forty steps, and with the pose that closes the
     * loop there are forty-one poses. */
    private static final int NUM_POSES = 41;

    /** The standard deviation of the odometry, in metres and radians. */
    private static final double ODOMETRY_SIGMA = 0.3;

    /** The standard deviation of the loop closure. */
    private static final double LOOP_SIGMA = 0.05;

    /** The number of times the optimisation is repeated. */
    private static final int REPEATS = 20;

    public static void main(String[] args) {
        try {
            run();
        } catch (Throwable t) {
            t.printStackTrace();
            System.exit(1);
        }
    }

    private static void run() {
        System.out.println("╔══════════════════════════════════════════════════════════════╗");
        System.out.println("║   GTSAM 4.2.0 via JavaCPP -- 2D pose-graph SLAM benchmark   ║");
        System.out.println("╚══════════════════════════════════════════════════════════════╝");
        System.out.println();

        // ── The trajectory ──────────────────────────────────────────────
        // The robot drives around a square of four metres a side, at a
        // constant speed, turning at the corners.
        Pose2[] truth = buildGroundTruth();
        System.out.printf("Ground truth: %d poses on a 4 m square loop%n", truth.length);

        // ── The measurements ────────────────────────────────────────────
        // The odometry is the truth plus a little noise, and it drifts:
        // each step is a little longer than it should be, so that the
        // trajectory it describes grows away from the truth.
        Pose2[] odometry = buildOdometry(truth);
        Pose2[] odometryRelative = relativeMeasurements(truth, odometry);

        // ── The factor graph ────────────────────────────────────────────
        NonlinearFactorGraph graph = buildGraph(odometryRelative);
        Values initialValues = buildInitialValues(truth, odometry);

        System.out.printf("Factor graph: %d prior factor(s), %d between factor(s)%n",
                1, NUM_POSES);
        System.out.println();

        // ── The error before the optimisation ───────────────────────────
        double initialError = graph.error(initialValues);
        System.out.printf("── Before the optimisation ─────────────────────────────────%n");
        System.out.printf("   graph error          : %.6f%n", initialError);
        printClosureError("   loop closure error   ", truth, initialValues);
        System.out.println();

        // ── The optimisation ────────────────────────────────────────────
        System.out.printf("── Optimisation (%d repeats) ────────────────────────────────%n", REPEATS);
        double[] times = new double[REPEATS];
        int iterations = 0;
        double finalError = 0;
        Values result = null;

        for (int i = 0; i < REPEATS; i++) {
            // A fresh graph and a fresh set of initial values for every
            // run: the optimiser mutates both, so they cannot be reused.
            NonlinearFactorGraph g = buildGraph(odometryRelative);
            Values v = buildInitialValues(truth, odometry);

            long t0 = System.nanoTime();
            LevenbergMarquardtOptimizer optimizer = new LevenbergMarquardtOptimizer(g, v);
            Values r = optimizer.optimize();
            long t1 = System.nanoTime();

            times[i] = (t1 - t0) / 1e6;
            iterations = (int) optimizer.iterations();
            finalError = optimizer.error();
            result = r;
        }

        java.util.Arrays.sort(times);
        System.out.printf("   iterations           : %d%n", iterations);
        System.out.printf("   final graph error    : %.3e%n", finalError);
        if (finalError > 1e-12) {
            System.out.printf("   error reduction      : %.1fx%n", initialError / finalError);
        } else {
            System.out.printf("   error reduction      : converged to machine precision%n");
        }
        System.out.printf("   time   (median)      : %.3f ms%n", times[REPEATS / 2]);
        System.out.printf("   time   (min / max)   : %.3f / %.3f ms%n",
                times[0], times[REPEATS - 1]);
        System.out.printf("   time per pose        : %.4f ms%n",
                times[REPEATS / 2] / NUM_POSES);
        System.out.println();

        // ── The trajectory that came out ────────────────────────────────
        Pose2[] optimised = new Pose2[NUM_POSES];
        for (int i = 0; i < NUM_POSES; i++) {
            Pose2 p = new Pose2();
            getPose2(result, i, p);
            optimised[i] = p;
        }

        System.out.printf("── After the optimisation ──────────────────────────────────%n");
        printClosureError("   loop closure error   ", truth, result);
        printPoseTable(truth, optimised);
        System.out.println();

        // ── The pictures ────────────────────────────────────────────────
        printAsciiPlot(truth, optimised);
        writeSvg(truth, odometry, optimised, "gtsam-posegraph-slam.svg");
        System.out.println();
        System.out.println("The optimised trajectory has been written to "
                + "gtsam-posegraph-slam.svg");
    }

    /* ── The ground truth ──────────────────────────────────────────────
     *
     * The robot drives around the four sides of a square of four metres
     * a side, and the poses are spread evenly along the perimeter, so
     * that the corners fall exactly on a pose.  The last pose is the
     * first one again: the loop closes. */
    private static Pose2[] buildGroundTruth() {
        Pose2[] truth = new Pose2[NUM_POSES];
        double side = 4.0;
        double step = 4 * side / (NUM_POSES - 1);
        for (int i = 0; i < NUM_POSES; i++) {
            double d = i * step;
            int leg = (int) (d / side);
            if (leg > 3) {
                leg = 3;
            }
            double within = d - leg * side;
            double x, y, theta;
            switch (leg) {
                case 0:  x = within;   y = 0;        theta = 0;             break;
                case 1:  x = side;     y = within;   theta = Math.PI / 2;   break;
                case 2:  x = side - within; y = side; theta = Math.PI;       break;
                default: x = 0;        y = side - within; theta = 3 * Math.PI / 2; break;
            }
            truth[i] = new Pose2(x, y, theta);
        }
        return truth;
    }

    /* ── The odometry ──────────────────────────────────────────────────
     *
     * The odometer is the truth plus a little noise, and the noise
     * has a bias: every step is a little too long.  That is what makes
     * the trajectory drift away from the truth, and it is what the
     * loop closure has to pull back.
     *
     * The bias is small enough for the problem to stay well
     * conditioned: the optimiser is a local one, and a trajectory that
     * has to be pulled back over a metre is a different optimisation
     * problem from one that has to be pulled back over a few
     * centimetres. */
    private static Pose2[] buildOdometry(Pose2[] truth) {
        Pose2[] odometry = new Pose2[truth.length];
        java.util.Random random = new java.util.Random(42);
        double drift = 0.005;
        for (int i = 0; i < truth.length; i++) {
            double x = truth[i].x() + drift * i + 0.05 * (random.nextDouble() - 0.5);
            double y = truth[i].y() + 0.05 * (random.nextDouble() - 0.5);
            double theta = truth[i].theta() + 0.02 * (random.nextDouble() - 0.5);
            odometry[i] = new Pose2(x, y, theta);
        }
        return odometry;
    }

    /* ── The relative measurements ────────────────────────────────────
     *
     * The factor between two poses carries the relative motion from
     * one to the other.  The odometer is used for the consecutive
     * poses, and the truth is used for the loop closure -- a real
     * system would get the loop closure from a place recogniser,
     * which is far more accurate than the odometer. */
    private static Pose2[] relativeMeasurements(Pose2[] truth, Pose2[] odometry) {
        Pose2[] relative = new Pose2[truth.length];
        relative[0] = new Pose2(0, 0, 0);
        for (int i = 1; i < truth.length - 1; i++) {
            relative[i] = between(odometry[i - 1], odometry[i]);
        }
        // The loop closure: the last pose and the first one are the
        // same place, so the relative motion is the one that closes
        // the loop.
        relative[truth.length - 1] = between(truth[truth.length - 1], truth[0]);
        return relative;
    }

    /** The relative motion from "from" to "to".
     *
     * GTSAM's Between(g, h) is g.inverse() * h, so that composing the
     * relative motion with the first pose gives the second one:
     *
     *     from * between(from, to) == to
     */
    private static Pose2 between(Pose2 from, Pose2 to) {
        return from.inverse().multiply(to);
    }

    /* ── The factor graph ──────────────────────────────────────────────
     *
     * A prior on the first pose, a between factor for every step of
     * the odometry, and a between factor for the loop closure. */
    private static NonlinearFactorGraph buildGraph(Pose2[] relative) {
        NonlinearFactorGraph graph = new NonlinearFactorGraph();

        // The prior: the first pose is at the origin, with no rotation.
        Isotropic priorModel = Isotropic.Sigma(3, 0.01);
        addPriorFactorPose2(graph, 0, new Pose2(0, 0, 0), priorModel);

        // The odometry.
        Isotropic odometryModel = Isotropic.Sigma(3, ODOMETRY_SIGMA);
        for (int i = 1; i < relative.length - 1; i++) {
            addBetweenFactorPose2(graph, i - 1, i, relative[i], odometryModel);
        }

        // The loop closure: the last pose is the first one.
        Isotropic loopModel = Isotropic.Sigma(3, LOOP_SIGMA);
        addBetweenFactorPose2(graph, relative.length - 1, 0,
                relative[relative.length - 1], loopModel);

        return graph;
    }

    /* ── The initial values ────────────────────────────────────────────
     *
     * The optimisation starts from the odometry, which is the drifted
     * trajectory. */
    private static Values buildInitialValues(Pose2[] truth, Pose2[] odometry) {
        Values values = new Values();
        for (int i = 0; i < truth.length; i++) {
            insertPose2(values, i, odometry[i]);
        }
        return values;
    }

    /* ── The measurements of the result ──────────────────────────────── */

    /** The distance between the last pose and the first one. */
    private static double closureError(Pose2[] truth, Values values) {
        Pose2 last = new Pose2();
        getPose2(values, truth.length - 1, last);
        Pose2 first = new Pose2();
        getPose2(values, 0, first);
        return Math.hypot(last.x() - first.x(), last.y() - first.y());
    }

    private static void printClosureError(String label, Pose2[] truth, Values values) {
        double e = closureError(truth, values);
        System.out.printf("%s: %.6f m%n", label, e);
    }

    private static void printPoseTable(Pose2[] truth, Pose2[] optimised) {
        System.out.println();
        System.out.println("   pose |    truth x      y     th | optimised x      y     th |   error");
        System.out.println("   -----+----------------------+----------------------+---------");
        int step = Math.max(1, truth.length / 10);
        double sum = 0;
        double max = 0;
        for (int i = 0; i < truth.length; i += step) {
            double e = Math.hypot(truth[i].x() - optimised[i].x(),
                                  truth[i].y() - optimised[i].y());
            System.out.printf("   %4d | %7.3f %7.3f %6.3f | %7.3f %7.3f %6.3f | %6.3f%n",
                    i,
                    truth[i].x(), truth[i].y(), truth[i].theta(),
                    optimised[i].x(), optimised[i].y(), optimised[i].theta(),
                    e);
        }
        for (int i = 0; i < truth.length; i++) {
            double e = Math.hypot(truth[i].x() - optimised[i].x(),
                                  truth[i].y() - optimised[i].y());
            sum += e;
            max = Math.max(max, e);
        }
        System.out.printf("%n   mean pose error      : %.4f m%n", sum / truth.length);
        System.out.printf("   worst pose error     : %.4f m%n", max);
    }

    /* ── The pictures ────────────────────────────────────────────────── */

    /** A plot of the truth and of the optimised trajectory, in ASCII. */
    private static void printAsciiPlot(Pose2[] truth, Pose2[] optimised) {
        final int w = 74, h = 32;
        char[][] canvas = new char[h][w];
        for (char[] row : canvas) {
            java.util.Arrays.fill(row, ' ');
        }

        // The bounds of the plot: the truth plus a margin.
        double minX = Double.MAX_VALUE, maxX = -Double.MAX_VALUE;
        double minY = Double.MAX_VALUE, maxY = -Double.MAX_VALUE;
        for (Pose2 p : truth) {
            minX = Math.min(minX, p.x());
            maxX = Math.max(maxX, p.x());
            minY = Math.min(minY, p.y());
            maxY = Math.max(maxY, p.y());
        }
        double margin = 0.5;
        minX -= margin; maxX += margin; minY -= margin; maxY += margin;

        // The projection of a pose onto the canvas.
        // (A lambda cannot capture the bounds, because they are computed
        // in the loop above, so the helper method is called directly.)

        // The truth: a dotted line.
        for (int i = 1; i < truth.length; i++) {
            int[] a = project(truth[i - 1], minX, maxX, minY, maxY, w, h);
            int[] b = project(truth[i], minX, maxX, minY, maxY, w, h);
            drawLine(canvas, a[0], a[1], b[0], b[1], '.');
        }
        // The optimised trajectory: a solid line.
        for (int i = 1; i < optimised.length; i++) {
            int[] a = project(optimised[i - 1], minX, maxX, minY, maxY, w, h);
            int[] b = project(optimised[i], minX, maxX, minY, maxY, w, h);
            drawLine(canvas, a[0], a[1], b[0], b[1], '#');
        }
        // The poses of the optimised trajectory: the points themselves.
        for (Pose2 p : optimised) {
            int[] xy = project(p, minX, maxX, minY, maxY, w, h);
            if (xy[0] >= 0 && xy[0] < w && xy[1] >= 0 && xy[1] < h) {
                canvas[xy[1]][xy[0]] = 'o';
            }
        }
        // The start and the end: the same place, so it is marked twice.
        int[] start = project(optimised[0], minX, maxX, minY, maxY, w, h);
        canvas[start[1]][start[0]] = 'S';

        System.out.println("── The trajectory ───────────────────────────────────────────");
        System.out.println("   '.' is the ground truth, '#' and 'o' are the optimised pose");
        System.out.println("   graph, 'S' is the start (and the end) of the loop.");
        System.out.println();
        for (char[] row : canvas) {
            System.out.println("   " + new String(row));
        }
    }

    /** The projection of a pose onto the ASCII canvas. */
    private static int[] project(Pose2 p, double minX, double maxX,
                                 double minY, double maxY, int w, int h) {
        int x = (int) Math.round((p.x() - minX) / (maxX - minX) * (w - 1));
        int y = (int) Math.round((maxY - p.y()) / (maxY - minY) * (h - 1));
        return new int[] { x, y };
    }

    /** The projection of a pose onto the SVG canvas. */
    private static double[] projectD(Pose2 p, double minX, double maxX,
                                     double minY, double maxY, double scale,
                                     int margin, int h) {
        return new double[] {
            margin + (p.x() - minX) * scale,
            h - margin - (p.y() - minY) * scale
        };
    }

    private static void drawLine(char[][] canvas, int x0, int y0, int x1, int y1, char c) {
        int dx = Math.abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
        int dy = -Math.abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
        int err = dx + dy;
        while (true) {
            if (x0 >= 0 && x0 < canvas[0].length && y0 >= 0 && y0 < canvas.length
                    && canvas[y0][x0] == ' ') {
                canvas[y0][x0] = c;
            }
            if (x0 == x1 && y0 == y1) {
                break;
            }
            int e2 = 2 * err;
            if (e2 >= dy) { err += dy; x0 += sx; }
            if (e2 <= dx) { err += dx; y0 += sy; }
        }
    }

    /** The same plot, as an SVG file. */
    private static void writeSvg(Pose2[] truth, Pose2[] odometry, Pose2[] optimised, String path) {
        final int w = 720, h = 620, margin = 40;
        double minX = Double.MAX_VALUE, maxX = -Double.MAX_VALUE;
        double minY = Double.MAX_VALUE, maxY = -Double.MAX_VALUE;
        for (Pose2 p : truth) {
            minX = Math.min(minX, p.x());
            maxX = Math.max(maxX, p.x());
            minY = Math.min(minY, p.y());
            maxY = Math.max(maxY, p.y());
        }
        double m = 0.5;
        minX -= m; maxX += m; minY -= m; maxY += m;
        double scale = Math.min((w - 2 * margin) / (maxX - minX),
                                (h - 2 * margin) / (maxY - minY));

        // The projection of a pose onto the SVG canvas.

        StringBuilder svg = new StringBuilder();
        svg.append(String.format(
                "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"%d\" height=\"%d\" "
                + "viewBox=\"0 0 %d %d\">%n", w, h, w, h));
        svg.append(String.format(
                "<rect width=\"%d\" height=\"%d\" fill=\"#fbfbfd\"/>%n", w, h));
        svg.append("<g stroke-linecap=\"round\" stroke-linejoin=\"round\">\n");

        // The ground truth.
        svg.append("<polyline fill=\"none\" stroke=\"#9aa0b5\" stroke-width=\"2\" "
                + "stroke-dasharray=\"6,5\" points=\"");
        for (Pose2 p : truth) {
            double[] xy = projectD(p, minX, maxX, minY, maxY, scale, margin, h);
            svg.append(String.format("%.2f,%.2f ", xy[0], xy[1]));
        }
        svg.append("\"/>\n");

        // The trajectory from the odometry alone, before the optimisation:
        // it drifts away from the truth and does not close the loop.
        svg.append("<polyline fill=\"none\" stroke=\"#f0902f\" stroke-width=\"2\" "
                + "opacity=\"0.85\" points=\"");
        for (Pose2 p : odometry) {
            double[] xy = projectD(p, minX, maxX, minY, maxY, scale, margin, h);
            svg.append(String.format("%.2f,%.2f ", xy[0], xy[1]));
        }
        svg.append("\"/>\n");

        // The optimised trajectory.
        svg.append("<polyline fill=\"none\" stroke=\"#2f6fed\" stroke-width=\"3\" points=\"");
        for (Pose2 p : optimised) {
            double[] xy = projectD(p, minX, maxX, minY, maxY, scale, margin, h);
            svg.append(String.format("%.2f,%.2f ", xy[0], xy[1]));
        }
        svg.append("\"/>\n");

        // The poses.
        for (Pose2 p : optimised) {
            double[] xy = projectD(p, minX, maxX, minY, maxY, scale, margin, h);
            svg.append(String.format(
                    "<circle cx=\"%.2f\" cy=\"%.2f\" r=\"4.5\" fill=\"#2f6fed\"/>%n",
                    xy[0], xy[1]));
        }
        // The start.
        double[] s = projectD(optimised[0], minX, maxX, minY, maxY, scale, margin, h);
        svg.append(String.format(
                "<circle cx=\"%.2f\" cy=\"%.2f\" r=\"7\" fill=\"none\" stroke=\"#e5484d\" "
                + "stroke-width=\"3\"/>%n", s[0], s[1]));
        svg.append(String.format(
                "<text x=\"%.2f\" y=\"%.2f\" font-family=\"Helvetica\" font-size=\"15\" "
                + "fill=\"#e5484d\" text-anchor=\"middle\">S</text>%n", s[0], s[1] - 12));

        svg.append("</g>\n");
        svg.append(String.format(
                "<text x=\"%d\" y=\"26\" font-family=\"Helvetica\" font-size=\"17\" "
                + "fill=\"#1b1d29\">GTSAM 2D pose-graph SLAM</text>%n", margin));
        svg.append(String.format(
                "<text x=\"%d\" y=\"48\" font-family=\"Helvetica\" font-size=\"13\" "
                + "fill=\"#5b6070\">grey dashed = ground truth, "
                + "orange = dead-reckoning (before), blue = optimised (after)</text>%n", margin));
        svg.append("</svg>\n");

        try (java.io.PrintWriter out =
                     new java.io.PrintWriter(path, "UTF-8")) {
            out.print(svg);
        } catch (java.io.IOException e) {
            System.out.println("Could not write " + path + ": " + e.getMessage());
        }
    }
}
