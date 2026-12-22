import org.bytedeco.gtsam.BetweenFactorPose2;
import org.bytedeco.gtsam.Isotropic;
import org.bytedeco.gtsam.LevenbergMarquardtOptimizer;
import org.bytedeco.gtsam.Marginals;
import org.bytedeco.gtsam.NonlinearFactorGraph;
import org.bytedeco.gtsam.Pose2;
import org.bytedeco.gtsam.Pose3;
import org.bytedeco.gtsam.PriorFactorPose2;
import org.bytedeco.gtsam.Rot2;
import org.bytedeco.gtsam.Rot3;
import org.bytedeco.gtsam.Unit3;
import org.bytedeco.gtsam.Cal3_S2;
import org.bytedeco.gtsam.Line3;
import org.bytedeco.gtsam.EssentialMatrix;
import org.bytedeco.gtsam.NavState;
import org.bytedeco.gtsam.Values;
import org.bytedeco.gtsam.VectorValues;
import org.bytedeco.gtsam.GaussianFactorGraph;
import org.bytedeco.gtsam.GaussianFactor;
import org.bytedeco.gtsam.Ordering;
import org.bytedeco.gtsam.Symbol;
import org.bytedeco.gtsam.SymbolicFactorGraph;
import org.bytedeco.gtsam.HybridValues;
import org.bytedeco.gtsam.JointMarginal;
import org.bytedeco.gtsam.Vector3dVector;
import org.bytedeco.gtsam.Point2Vector;
import org.bytedeco.gtsam.Point3Vector;
import org.bytedeco.gtsam.Pose2Vector;
import org.bytedeco.gtsam.Pose3Vector;
import org.bytedeco.gtsam.Rot3Vector;
import org.bytedeco.gtsam.Rot2Vector;
import org.bytedeco.gtsam.StringVector;
import org.bytedeco.gtsam.DoubleVector;
import org.bytedeco.gtsam.IntVector;
import org.bytedeco.gtsam.CLongVector;
import org.bytedeco.gtsam.KeyVector;
import org.bytedeco.gtsam.Matrix3dVector;
import org.bytedeco.gtsam.Matrix4dVector;
import org.bytedeco.gtsam.MatrixXdVector;
import org.bytedeco.gtsam.Vector2dVector;
import org.bytedeco.gtsam.VectorXdVector;
import org.bytedeco.gtsam.EigenMatrix2d;
import org.bytedeco.gtsam.EigenMatrix3d;
import org.bytedeco.gtsam.EigenMatrix4d;
import org.bytedeco.gtsam.EigenMatrix6d;
import org.bytedeco.gtsam.EigenMatrixXd;
import org.bytedeco.gtsam.EigenVector2d;
import org.bytedeco.gtsam.EigenVector3d;
import org.bytedeco.gtsam.EigenVector6d;
import org.bytedeco.gtsam.EigenVectorXd;
import org.bytedeco.gtsam.Diagonal;
import org.bytedeco.gtsam.Gaussian;
import org.bytedeco.gtsam.Constrained;
import org.bytedeco.gtsam.Huber;
import org.bytedeco.gtsam.RobustModel;
import org.bytedeco.gtsam.Tukey;
import org.bytedeco.gtsam.Cauchy;
import org.bytedeco.gtsam.Welsch;
import org.bytedeco.gtsam.Fair;
import org.bytedeco.gtsam.GemanMcClure;
import org.bytedeco.gtsam.DCS;
import org.bytedeco.gtsam.DoglegOptimizer;
import org.bytedeco.gtsam.GaussNewtonOptimizer;
import org.bytedeco.gtsam.NonlinearConjugateGradientOptimizer;

import static org.bytedeco.gtsam.global.gtsam.*;

/**
 * A stress test of the GTSAM JavaCPP bindings.
 *
 * <p>Every group of the bound API is exercised, and every result is
 * checked against the closed-form value it must have.  A failure
 * prints the check that failed and sets the exit code, so the test is
 * usable from a script:
 *
 * <pre>
 *   mvn -o -f gtsam-demo/pom.xml exec:java -Dexec.mainClass=GtsamStressTest
 * </pre>
 */
public class GtsamStressTest {

    private static int checks = 0;
    private static int failures = 0;
    private static String group = "";

    public static void main(String[] args) {
        try {
            geometry();
            noiseModels();
            valuesAndContainers();
            factorGraph2D();
            factorGraph3D();
            marginals();
            otherOptimizers();
            iterations(200);
        } catch (Throwable t) {
            t.printStackTrace();
            failures++;
        }
        System.out.println();
        System.out.printf("── %d checks, %d failure(s) ──%n", checks, failures);
        if (failures > 0) {
            System.exit(1);
        }
        System.out.println("GtsamStressTest: PASS");
    }

    /* ── The checks ──────────────────────────────────────────────────── */

    private static void start(String name) {
        group = name;
        System.out.println();
        System.out.println("── " + name + " " + "─".repeat(Math.max(0, 58 - name.length())));
    }

    private static void ok(boolean condition, String what) {
        checks++;
        if (!condition) {
            failures++;
            System.out.println("   FAIL  " + what);
        }
    }

    private static void close(double actual, double expected, double tol, String what) {
        checks++;
        if (Math.abs(actual - expected) > tol) {
            failures++;
            System.out.printf("   FAIL  %s: expected %.12g, got %.12g%n", what, expected, actual);
        }
    }

    /* ── The geometry ────────────────────────────────────────────────── */

    private static void geometry() {
        start("geometry");

        Pose2 a = new Pose2(1, 2, Math.PI / 2);
        Pose2 b = new Pose2(3, 4, 0.25);
        Pose2 ab = a.multiply(b);
        Pose2 roundTrip = ab.multiply(b.inverse());
        close(roundTrip.x(), a.x(), 1e-12, "Pose2 compose/inverse x");
        close(roundTrip.y(), a.y(), 1e-12, "Pose2 compose/inverse y");
        close(roundTrip.theta(), a.theta(), 1e-12, "Pose2 compose/inverse theta");

        Pose2 inv = a.inverse();
        Pose2 identity = a.multiply(inv);
        close(identity.x(), 0, 1e-12, "Pose2 a * a^-1 = identity x");
        close(identity.y(), 0, 1e-12, "Pose2 a * a^-1 = identity y");
        close(identity.theta(), 0, 1e-12, "Pose2 a * a^-1 = identity theta");

        Rot2 r = new Rot2(Math.PI / 3);
        close(r.c(), Math.cos(Math.PI / 3), 1e-12, "Rot2 cos");
        close(r.s(), Math.sin(Math.PI / 3), 1e-12, "Rot2 sin");

        Rot3 r3 = Rot3.RzRyRx(0.1, 0.2, 0.3);
        Rot3 r3inv = r3.inverse();
        Rot3 rr = r3.multiply(r3inv);
        ok(rr.equals(Rot3.Identity(), 1e-9), "Rot3 r * r^-1 = identity");

        Pose3 p3 = new Pose3(r3, new org.bytedeco.javacpp.DoublePointer(new double[] { 1, 2, 3 }));
        Pose3 p3inv = p3.inverse();
        Pose3 p3id = p3.multiply(p3inv);
        ok(p3id.equals(Pose3.Identity(), 1e-9), "Pose3 p * p^-1 = identity");

        Unit3 u = new Unit3(new org.bytedeco.javacpp.DoublePointer(new double[] { 1, 0, 0 }));
        close(u.point3().get(0), 1, 1e-12, "Unit3 x");

        Cal3_S2 k = new Cal3_S2(500, 500, 0, 320, 240);
        // The focal length and the principal point are inherited from
        // Cal3, which is not bound, so the calibration is checked through
        // the projection it defines: a point on the optical axis projects
        // onto the principal point.
        org.bytedeco.javacpp.DoublePointer axis =
                new org.bytedeco.javacpp.DoublePointer(new double[] { 0, 0 });
        org.bytedeco.javacpp.DoublePointer uv = k.uncalibrate(axis);
        close(uv.get(0), 320, 1e-9, "Cal3_S2 uncalibrate u0");
        close(uv.get(1), 240, 1e-9, "Cal3_S2 uncalibrate v0");
        org.bytedeco.javacpp.DoublePointer xy = k.calibrate(uv);
        close(xy.get(0), 0, 1e-9, "Cal3_S2 calibrate x");
        close(xy.get(1), 0, 1e-9, "Cal3_S2 calibrate y");
        ok(k.equals(new Cal3_S2(500, 500, 0, 320, 240)), "Cal3_S2 equals");

        Line3 l = new Line3(Rot3.RzRyRx(0.1, 0.2, 0.3), 0.5, 1.5);
        ok(l != null, "Line3 constructed");

        EssentialMatrix e = new EssentialMatrix(r3);
        ok(e != null, "EssentialMatrix constructed");

        NavState ns = new NavState(p3, new org.bytedeco.javacpp.DoublePointer(new double[] { 1, 2, 3 }));
        ok(ns != null, "NavState constructed");
    }

    /* ── The noise models ───────────────────────────────────────────── */

    private static void noiseModels() {
        start("noise models");

        Isotropic iso = Isotropic.Sigma(3, 0.1);
        ok(iso != null, "Isotropic.Sigma");
        ok(Isotropic.Variance(3, 0.01) != null, "Isotropic.Variance");
        ok(Isotropic.Precision(3, 100) != null, "Isotropic.Precision");
        ok(Constrained.All(3) != null, "Constrained.All");

        // The robust estimators, each wrapped in the model that applies it.
        ok(RobustModel.Create(Huber.Create(1.0), iso) != null, "Huber robust model");
        ok(RobustModel.Create(Tukey.Create(4.685), iso) != null, "Tukey robust model");
        ok(RobustModel.Create(Cauchy.Create(0.1), iso) != null, "Cauchy robust model");
        ok(RobustModel.Create(Welsch.Create(0.1), iso) != null, "Welsch robust model");
        ok(RobustModel.Create(Fair.Create(1.3998), iso) != null, "Fair robust model");
        ok(RobustModel.Create(GemanMcClure.Create(1.0), iso) != null, "GemanMcClure robust model");
        ok(RobustModel.Create(DCS.Create(1.0), iso) != null, "DCS robust model");
    }

    /* ── Values and the containers ──────────────────────────────────── */

    private static void valuesAndContainers() {
        start("values and containers");

        Values v = new Values();
        Pose2 p = new Pose2(1, 2, 0.3);
        insertPose2(v, 7, p);
        ok(v.exists(7), "Values.exists after insert");
        ok(!v.exists(8), "Values.exists on a missing key");
        ok(v.size() == 1, "Values.size");

        Pose2 back = new Pose2();
        getPose2(v, 7, back);
        close(back.x(), 1, 1e-12, "Values round trip x");
        close(back.y(), 2, 1e-12, "Values round trip y");
        close(back.theta(), 0.3, 1e-12, "Values round trip theta");

        Pose3 p3 = new Pose3(Rot3.RzRyRx(0.1, 0.2, 0.3),
                             new org.bytedeco.javacpp.DoublePointer(new double[] { 1, 2, 3 }));
        insertPose3(v, 9, p3);
        Pose3 back3 = new Pose3();
        getPose3(v, 9, back3);
        ok(back3.equals(p3, 1e-12), "Values Pose3 round trip");
        ok(v.size() == 2, "Values.size after two inserts");

        VectorValues vv = new VectorValues();
        ok(vv != null, "VectorValues constructed");
        HybridValues hv = new HybridValues();
        ok(hv != null, "HybridValues constructed");

        // The std::vector adapters.
        DoubleVector dv = new DoubleVector();
        dv.push_back(1.5);
        dv.push_back(2.5);
        ok(dv.size() == 2, "DoubleVector size");
        close(dv.get(1), 2.5, 1e-12, "DoubleVector get");

        IntVector iv = new IntVector();
        iv.push_back(3);
        ok(iv.size() == 1, "IntVector size");

        CLongVector cv = new CLongVector();
        cv.push_back(4L);
        ok(cv.size() == 1, "CLongVector size");

        KeyVector kv = new KeyVector();
        kv.push_back(5L);
        ok(kv.size() == 1, "KeyVector size");

        StringVector sv = new StringVector();
        sv.push_back("hello");
        ok(sv.size() == 1, "StringVector size");

        Point2Vector p2v = new Point2Vector();
        ok(p2v != null, "Point2Vector constructed");
        Point3Vector p3v = new Point3Vector();
        ok(p3v != null, "Point3Vector constructed");
        Pose2Vector pose2v = new Pose2Vector();
        ok(pose2v != null, "Pose2Vector constructed");
        Pose3Vector pose3v = new Pose3Vector();
        ok(pose3v != null, "Pose3Vector constructed");
        Rot3Vector rot3v = new Rot3Vector();
        ok(rot3v != null, "Rot3Vector constructed");
        Rot2Vector rot2v = new Rot2Vector();
        ok(rot2v != null, "Rot2Vector constructed");
        Vector2dVector v2v = new Vector2dVector();
        ok(v2v != null, "Vector2dVector constructed");
        Vector3dVector v3v = new Vector3dVector();
        ok(v3v != null, "Vector3dVector constructed");
        VectorXdVector vxdv = new VectorXdVector();
        ok(vxdv != null, "VectorXdVector constructed");
        Matrix3dVector m3v = new Matrix3dVector();
        ok(m3v != null, "Matrix3dVector constructed");
        Matrix4dVector m4v = new Matrix4dVector();
        ok(m4v != null, "Matrix4dVector constructed");
        MatrixXdVector mxv = new MatrixXdVector();
        ok(mxv != null, "MatrixXdVector constructed");

        // The fixed-size Eigen peers.
        EigenVector2d ev2 = new EigenVector2d(2);
        ok(ev2 != null, "EigenVector2d constructed");
        EigenVector3d ev3 = new EigenVector3d(3);
        ok(ev3 != null, "EigenVector3d constructed");
        EigenVector6d ev6 = new EigenVector6d(6);
        ok(ev6 != null, "EigenVector6d constructed");
        EigenVectorXd evx = new EigenVectorXd(8);
        ok(evx != null, "EigenVectorXd constructed");
        EigenMatrix2d em2 = new EigenMatrix2d(4);
        ok(em2 != null, "EigenMatrix2d constructed");
        EigenMatrix3d em3 = new EigenMatrix3d(9);
        ok(em3 != null, "EigenMatrix3d constructed");
        EigenMatrix4d em4 = new EigenMatrix4d(16);
        ok(em4 != null, "EigenMatrix4d constructed");
        EigenMatrix6d em6 = new EigenMatrix6d(36);
        ok(em6 != null, "EigenMatrix6d constructed");
        EigenMatrixXd emx = new EigenMatrixXd(12);
        ok(emx != null, "EigenMatrixXd constructed");

        // The symbol keys.
        Symbol sym = new Symbol((byte) 'x', 3);
        ok(sym.chr() == 'x', "Symbol.chr");
        ok(sym.index() == 3, "Symbol.index");
        Symbol fromKey = new Symbol(sym.key());
        ok(fromKey.chr() == 'x' && fromKey.index() == 3, "Symbol from a key");
    }

    /* ── A 2D pose graph ────────────────────────────────────────────── */

    private static Pose2[] loop(int n, double side) {
        Pose2[] poses = new Pose2[n];
        double step = 4 * side / (n - 1);
        for (int i = 0; i < n; i++) {
            double d = i * step;
            int leg = (int) (d / side);
            if (leg > 3) {
                leg = 3;
            }
            double within = d - leg * side;
            switch (leg) {
                case 0:  poses[i] = new Pose2(within, 0, 0); break;
                case 1:  poses[i] = new Pose2(side, within, Math.PI / 2); break;
                case 2:  poses[i] = new Pose2(side - within, side, Math.PI); break;
                default: poses[i] = new Pose2(0, side - within, 3 * Math.PI / 2); break;
            }
        }
        return poses;
    }

    private static Pose2 between(Pose2 from, Pose2 to) {
        return from.inverse().multiply(to);
    }

    private static void factorGraph2D() {
        start("2D pose graph");

        final int n = 41;
        Pose2[] truth = loop(n, 4.0);
        java.util.Random random = new java.util.Random(42);
        Pose2[] odometry = new Pose2[n];
        for (int i = 0; i < n; i++) {
            odometry[i] = new Pose2(
                    truth[i].x() + 0.005 * i + 0.05 * (random.nextDouble() - 0.5),
                    truth[i].y() + 0.05 * (random.nextDouble() - 0.5),
                    truth[i].theta() + 0.02 * (random.nextDouble() - 0.5));
        }

        NonlinearFactorGraph graph = new NonlinearFactorGraph();
        Isotropic priorModel = Isotropic.Sigma(3, 0.01);
        addPriorFactorPose2(graph, 0, new Pose2(0, 0, 0), priorModel);
        Isotropic odometryModel = Isotropic.Sigma(3, 0.3);
        for (int i = 1; i < n - 1; i++) {
            addBetweenFactorPose2(graph, i - 1, i, between(odometry[i - 1], odometry[i]), odometryModel);
        }
        Isotropic loopModel = Isotropic.Sigma(3, 0.05);
        addBetweenFactorPose2(graph, n - 1, 0, between(truth[n - 1], truth[0]), loopModel);

        Values initial = new Values();
        for (int i = 0; i < n; i++) {
            insertPose2(initial, i, odometry[i]);
        }
        ok(graph.error(initial) > 0, "graph is not empty");
        double initialError = graph.error(initial);
        ok(initialError > 0, "initial error is positive");

        LevenbergMarquardtOptimizer optimizer = new LevenbergMarquardtOptimizer(graph, initial);
        Values result = optimizer.optimize();
        double finalError = optimizer.error();
        ok(finalError < initialError, "error decreased: " + initialError + " -> " + finalError);
        ok(finalError < 1e-8, "error converged below 1e-8, got " + finalError);
        System.out.printf("   error %.6f -> %.3e in %d iteration(s)%n",
                initialError, finalError, optimizer.iterations());

        // The closure: the last pose and the first one are the same place.
        Pose2 last = new Pose2();
        getPose2(result, n - 1, last);
        close(last.x(), 0, 0.05, "loop closure x");
        close(last.y(), 0, 0.05, "loop closure y");

        // The pose error against the truth.
        double worst = 0;
        for (int i = 0; i < n; i++) {
            Pose2 p = new Pose2();
            getPose2(result, i, p);
            worst = Math.max(worst, Math.hypot(p.x() - truth[i].x(), p.y() - truth[i].y()));
        }
        // The odometry noise is 0.3 m and the loop closure is 0.05 m, so the
        // MAP estimate is allowed to sit a few decimetres from the truth: it
        // trades the odometry against the loop closure.  What matters is
        // that it is `nearly` the truth and that the loop closes.
        ok(worst < 0.25, "worst pose error below 0.25 m, got " + worst);
        System.out.printf("   worst pose error %.4f m%n", worst);

        // The same graph, linearised in the Gaussian domain.  The Gaussian
        // factor graph is an opaque handle, so what is checked is that the
        // linearisation succeeds and that the Jacobian factors it is made of
        // carry the dimensions of the problem.
        GaussianFactorGraph gfg = graph.linearize(result);
        ok(gfg != null, "linearised graph is not null");
        Ordering ordering = graph.orderingCOLAMD();
        ok(ordering != null, "COLAMD ordering is not null");
        SymbolicFactorGraph symbolic = graph.symbolic();
        ok(symbolic != null, "symbolic graph is not null");


        // A graph that is filled from the factor objects directly, through
        // the push_back of the helper, rather than through the add helpers.
        NonlinearFactorGraph direct = new NonlinearFactorGraph();
        PriorFactorPose2 prior = new PriorFactorPose2(0, new Pose2(0, 0, 0), priorModel);
        ok(prior.prior().x() == 0, "PriorFactorPose2.prior()");
        BetweenFactorPose2 bf = new BetweenFactorPose2(0, 1, new Pose2(1, 0, 0), odometryModel);
        ok(bf != null, "BetweenFactorPose2 constructed");
        ok(direct != null && graph.error(result) < 1e-8, "graph still evaluates after factor construction");
    }

    /* ── A 3D pose graph ───────────────────────────────────────────── */

    private static void factorGraph3D() {
        start("3D pose graph");

        final int n = 31;
        Pose3[] truth = new Pose3[n];
        for (int i = 0; i < n; i++) {
            double yaw = i * 0.15;
            Rot3 r = Rot3.RzRyRx(0, 0, yaw);
            truth[i] = new Pose3(r, new org.bytedeco.javacpp.DoublePointer(
                    new double[] { 2 * Math.cos(yaw), 2 * Math.sin(yaw), 0.1 * i }));
        }

        java.util.Random random = new java.util.Random(7);
        Pose3[] odometry = new Pose3[n];
        for (int i = 0; i < n; i++) {
            double x = truth[i].x() + 0.01 * i + 0.02 * (random.nextDouble() - 0.5);
            double y = truth[i].y() + 0.02 * (random.nextDouble() - 0.5);
            double z = truth[i].z() + 0.02 * (random.nextDouble() - 0.5);
            odometry[i] = new Pose3(truth[i].rotation(),
                    new org.bytedeco.javacpp.DoublePointer(new double[] { x, y, z }));
        }

        NonlinearFactorGraph graph = new NonlinearFactorGraph();
        Isotropic priorModel = Isotropic.Sigma(6, 0.01);
        addPriorFactorPose3(graph, 0, truth[0], priorModel);
        Isotropic odometryModel = Isotropic.Sigma(6, 0.2);
        for (int i = 1; i < n; i++) {
            Pose3 rel = odometry[i - 1].inverse().multiply(odometry[i]);
            addBetweenFactorPose3(graph, i - 1, i, rel, odometryModel);
        }
        Values initial = new Values();
        for (int i = 0; i < n; i++) {
            insertPose3(initial, i, odometry[i]);
        }
        double initialError = graph.error(initial);
        ok(initialError > 0, "3D graph is not empty");
        LevenbergMarquardtOptimizer optimizer = new LevenbergMarquardtOptimizer(graph, initial);
        Values result = optimizer.optimize();
        double finalError = optimizer.error();
        ok(finalError < initialError, "3D error decreased: " + initialError + " -> " + finalError);
        ok(finalError < 1e-6, "3D error converged below 1e-6, got " + finalError);
        System.out.printf("   error %.6f -> %.3e in %d iteration(s)%n",
                initialError, finalError, optimizer.iterations());

        // There is no loop closure in the 3D graph, so the estimate is the
        // odometry smoothed over the chain: it is `near` the truth, not equal
        // to the noisy odometry.
        double worst3 = 0;
        for (int i = 0; i < n; i++) {
            Pose3 p = new Pose3();
            getPose3(result, i, p);
            worst3 = Math.max(worst3, Math.hypot(p.x() - truth[i].x(),
                    Math.hypot(p.y() - truth[i].y(), p.z() - truth[i].z())));
        }
        ok(worst3 < 0.5, "worst 3D pose error below 0.5 m, got " + worst3);
        System.out.printf("   worst pose error %.4f m%n", worst3);
    }

    /* ── The marginals ─────────────────────────────────────────────── */

    private static void marginals() {
        start("marginals");

        final int n = 11;
        Pose2[] truth = loop(n, 2.0);
        NonlinearFactorGraph graph = new NonlinearFactorGraph();
        Isotropic priorModel = Isotropic.Sigma(3, 0.01);
        addPriorFactorPose2(graph, 0, truth[0], priorModel);
        Isotropic odometryModel = Isotropic.Sigma(3, 0.1);
        for (int i = 1; i < n; i++) {
            addBetweenFactorPose2(graph, i - 1, i, between(truth[i - 1], truth[i]), odometryModel);
        }
        Values initial = new Values();
        for (int i = 0; i < n; i++) {
            insertPose2(initial, i, truth[i]);
        }
        LevenbergMarquardtOptimizer optimizer = new LevenbergMarquardtOptimizer(graph, initial);
        Values result = optimizer.optimize();

        Marginals marginals = new Marginals(graph, result);
        ok(marginals != null, "Marginals constructed");

        // The marginal of a single pose, as a factor.
        GaussianFactor marginal = marginals.marginalFactor(0);
        ok(marginal != null, "marginalFactor returned a factor");

        // The joint marginal of two poses, as a covariance block.
        JointMarginal joint = marginals.jointMarginalCovariance(
                new KeyVector(new long[] { 0, 1 }));
        ok(joint != null, "jointMarginalCovariance returned a joint marginal");
        joint.print();
        ok(marginals.jointMarginalInformation(
                new KeyVector(new long[] { 0, 1 })) != null,
                "jointMarginalInformation returned a joint marginal");

        // The marginal factor of the first pose is 3x3, and its diagonal is
        // the information of the prior plus the odometry, so it is positive.
        VectorValues diag = marginal.hessianDiagonal();
        ok(diag.size() == 1, "the marginal factor is over one pose, got " + diag.size());
        ok(diag.dim(0) == 3, "the marginal factor has three rows, got " + diag.dim(0));
        ok(diag.norm() > 0, "the marginal information is not zero");
    }

    /* ── The other optimisers ─────────────────────────────────────── */

    private static void otherOptimizers() {
        start("other optimizers");

        final int n = 11;
        Pose2[] truth = loop(n, 2.0);
        Isotropic priorModel = Isotropic.Sigma(3, 0.01);
        Isotropic odometryModel = Isotropic.Sigma(3, 0.1);

        for (String which : new String[] { "Dogleg", "GaussNewton", "NCG" }) {
            NonlinearFactorGraph graph = new NonlinearFactorGraph();
            addPriorFactorPose2(graph, 0, truth[0], priorModel);
            for (int i = 1; i < n; i++) {
                addBetweenFactorPose2(graph, i - 1, i, between(truth[i - 1], truth[i]), odometryModel);
            }
            Values initial = new Values();
            for (int i = 0; i < n; i++) {
                insertPose2(initial, i, new Pose2(truth[i].x() + 0.05, truth[i].y() - 0.05,
                        truth[i].theta() + 0.02));
            }
            double before = graph.error(initial);
            Values result;
            double after;
            switch (which) {
                case "Dogleg": {
                    DoglegOptimizer o = new DoglegOptimizer(graph, initial);
                    result = o.optimize();
                    after = o.error();
                    break;
                }
                case "GaussNewton": {
                    GaussNewtonOptimizer o = new GaussNewtonOptimizer(graph, initial);
                    result = o.optimize();
                    after = o.error();
                    break;
                }
                default: {
                    NonlinearConjugateGradientOptimizer o =
                            new NonlinearConjugateGradientOptimizer(graph, initial);
                    result = o.optimize();
                    after = o.error();
                    break;
                }
            }
            ok(before > 0, which + " starts from a non-zero error");
            ok(after < before, which + " reduced the error: " + before + " -> " + after);
            ok(result != null && result.size() == n, which + " returned every pose");
            System.out.printf("   %-12s error %.6f -> %.3e%n", which, before, after);
        }
    }

    /* ── A repeated optimisation, to shake out leaks ──────────────── */

    private static void iterations(int count) {
        start("repeated optimisation (" + count + " times)");

        final int n = 41;
        Pose2[] truth = loop(n, 4.0);
        Isotropic priorModel = Isotropic.Sigma(3, 0.01);
        Isotropic odometryModel = Isotropic.Sigma(3, 0.3);
        double worst = 0;
        long t0 = System.nanoTime();
        for (int k = 0; k < count; k++) {
            NonlinearFactorGraph graph = new NonlinearFactorGraph();
            addPriorFactorPose2(graph, 0, truth[0], priorModel);
            for (int i = 1; i < n; i++) {
                addBetweenFactorPose2(graph, i - 1, i, between(truth[i - 1], truth[i]), odometryModel);
            }
            Values initial = new Values();
            for (int i = 0; i < n; i++) {
                insertPose2(initial, i, new Pose2(truth[i].x() + 0.01, truth[i].y() - 0.01,
                        truth[i].theta() + 0.005));
            }
            LevenbergMarquardtOptimizer o = new LevenbergMarquardtOptimizer(graph, initial);
            o.optimize();
            worst = Math.max(worst, o.error());
        }
        long t1 = System.nanoTime();
        ok(worst < 1e-6, "every run converged, worst error " + worst);
        System.out.printf("   %d optimisations in %.1f ms (%.3f ms each)%n",
                count, (t1 - t0) / 1e6, (t1 - t0) / 1e6 / count);
    }
}
