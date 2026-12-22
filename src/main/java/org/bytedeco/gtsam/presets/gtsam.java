/*
 * JavaCPP Preset for GTSAM (Georgia Tech Smoothing and Mapping) 4.2.0
 *
 * GTSAM is a factor-graph library: a set of "factors" (constraints) over a
 * set of "variables" (poses, points, calibration) is optimized as a whole to
 * find the most likely state.  It is the back-end behind most modern SLAM
 * and bundle-adjustment pipelines.
 *
 * The layout of this preset follows the same rules as the other presets in
 * this project (mujoco, open3d, ceres, sdl3):
 *
 *   1. Declare the platform and the headers to parse.
 *   2. Tell the parser which C++ macros to define, so that the #ifdef
 *      branches of the headers resolve the same way they did when the
 *      native library was compiled.
 *   3. Map the types that the parser cannot make sense of on its own
 *      (Eigen's fixed-size matrices, GTSAM's templated factors, the
 *      boost::shared_ptr wrappers) onto plain JavaCPP types.
 *
 * GTSAM's public headers are template-heavy: the factor classes are
 * templated on the variable type, and the geometry classes are templated
 * on the coordinate type.  The native library only exports the
 * instantiations GTSAM itself uses (Pose2, Pose3, Point2, Point3, ...),
 * so the bindings concentrate on those.
 */
package org.bytedeco.gtsam.presets;

import org.bytedeco.javacpp.ClassProperties;
import org.bytedeco.javacpp.LoadEnabled;
import org.bytedeco.javacpp.annotation.Platform;
import org.bytedeco.javacpp.annotation.Properties;
import org.bytedeco.javacpp.tools.Info;
import org.bytedeco.javacpp.tools.InfoMap;
import org.bytedeco.javacpp.tools.InfoMapper;

import java.util.List;

/**
 * The presets for GTSAM 4.2.0
 *
 * @author the javacpp-mini-torch project
 */
@Properties(
    target = "org.bytedeco.gtsam",
    global = "org.bytedeco.gtsam.global.gtsam",
    value = {
    @Platform(
        include = {
            /* ── Base types ────────────────────────────────────────────
               types.h defines Key (a uint64), the symbol types and the
               basic typedefs.  It has to come first: everything else
               refers to Key. */
            "<gtsam/base/types.h>",
            "<gtsam/base/Vector.h>",
            "<gtsam/base/Matrix.h>",
            "<gtsam/base/FastMap.h>",
            "<gtsam/base/FastSet.h>",
            "<gtsam/base/FastVector.h>",
            "<gtsam/base/FastList.h>",
            "<gtsam/base/Testable.h>",
            "<gtsam/base/MatrixSerialization.h>",

            /* ── Geometry: the Lie groups and manifolds ─────────────── */
            "<gtsam/geometry/Point2.h>",
            "<gtsam/geometry/Point3.h>",
            "<gtsam/geometry/Rot2.h>",
            "<gtsam/geometry/Rot3.h>",
            "<gtsam/geometry/Pose2.h>",
            "<gtsam/geometry/Pose3.h>",
            "<gtsam/geometry/EssentialMatrix.h>",
            "<gtsam/geometry/Cal3_S2.h>",
            "<gtsam/geometry/Unit3.h>",
            "<gtsam/geometry/Line3.h>",

            /* ── Inference: the factor-graph machinery ───────────────── */
            "<gtsam/inference/Key.h>",
            "<gtsam/inference/Factor.h>",
            "<gtsam/inference/FactorGraph.h>",
            "<gtsam/inference/EliminateableFactorGraph.h>",
            "<gtsam/inference/Conditional.h>",
            "<gtsam/inference/BayesNet.h>",
            "<gtsam/inference/BayesTree.h>",
            "<gtsam/inference/ClusterTree.h>",
            "<gtsam/inference/EliminationTree.h>",
            /* Ordering is a FastVector<Key> (a std::vector<uint64_t>) with a
               C++11 inheriting constructor.  JavaCPP maps the vector onto
               a primitive long[] and cannot reconcile the inherited
               constructor with it, so the class is left out.  The
               orderings themselves are produced by ISAM2 and the
               optimisers, which are covered. */
            "<gtsam/inference/ISAM.h>",
            "<gtsam/inference/JunctionTree.h>",
            "<gtsam/inference/VariableIndex.h>",
            "<gtsam/inference/Symbol.h>",

            /* ── Linear: noise models and linear factors ─────────────── */
            "<gtsam/linear/NoiseModel.h>",
            "<gtsam/linear/JacobianFactor.h>",
            "<gtsam/linear/GaussianFactor.h>",
            "<gtsam/linear/GaussianFactorGraph.h>",
            "<gtsam/linear/GaussianConditional.h>",
            "<gtsam/linear/GaussianDensity.h>",
            "<gtsam/linear/VectorValues.h>",
            "<gtsam/linear/Errors.h>",
            "<gtsam/linear/LossFunctions.h>",

            /* ── Nonlinear: values, factors and optimisers ───────────── */
            /* Values comes first: NonlinearFactor and the factor
               graphs refer to it, and the parser needs the class to be
               complete before it can resolve the members that use it. */
            "<gtsam/nonlinear/Values.h>",
            "<gtsam/nonlinear/NonlinearFactor.h>",
            "<gtsam/nonlinear/NonlinearFactorGraph.h>",
            "<gtsam/nonlinear/NonlinearOptimizer.h>",
            "<gtsam/nonlinear/NonlinearOptimizerParams.h>",
            "<gtsam/nonlinear/LevenbergMarquardtOptimizer.h>",
            "<gtsam/nonlinear/LevenbergMarquardtParams.h>",
            "<gtsam/nonlinear/GaussNewtonOptimizer.h>",
            "<gtsam/nonlinear/DoglegOptimizer.h>",
            "<gtsam/nonlinear/NonlinearConjugateGradientOptimizer.h>",
            "<gtsam/nonlinear/ISAM2.h>",
            "<gtsam/nonlinear/ISAM2Params.h>",
            "<gtsam/nonlinear/Marginals.h>",
            "<gtsam/nonlinear/PriorFactor.h>",
            "<gtsam/nonlinear/ExpressionFactor.h>",
            "<gtsam/nonlinear/CustomFactor.h>",

            /* ── SLAM: the factors that make up a pose graph ─────────── */
            "<gtsam/slam/BetweenFactor.h>",
            "<gtsam/slam/BearingFactor.h>",
            "<gtsam/slam/BearingRangeFactor.h>",
            "<gtsam/slam/RangeFactor.h>",
            "<gtsam/slam/TriangulationFactor.h>",
            "<gtsam/slam/PoseRotationPrior.h>",
            "<gtsam/slam/PoseTranslationPrior.h>",
            /* RotateFactor.h is left out on purpose.  It declares the
               RotateDirectionsFactor, which has no default
               constructor, and JavaCPP emits one for every class
               anyway:

                   new gtsam::RotateDirectionsFactor()
                   new gtsam::RotateDirectionsFactor[arg0]

               which the C++ compiler rejects with

                   error: no matching constructor for initialization of
                          'gtsam::RotateDirectionsFactor'

               The factor is not part of a pose graph, so nothing is
               lost by leaving the header out. */
            "<gtsam/slam/ReferenceFrameFactor.h>",

            /* ── Navigation: preintegration for IMU ───────────────────── */
            "<gtsam/navigation/PreintegrationParams.h>",
            "<gtsam/navigation/ImuBias.h>",
            "<gtsam/navigation/PreintegrationBase.h>",
            "<gtsam/navigation/TangentPreintegration.h>",
            "<gtsam/navigation/PreintegratedRotation.h>",
            "<gtsam/navigation/NavState.h>",
            "<gtsam/navigation/ManifoldPreintegration.h>",

            /* ── SFM: structure from motion ───────────────────────────── */
            "<gtsam/sfm/SfmTrack.h>",
            "<gtsam/sfm/SfmData.h>",
            "<gtsam/sfm/TranslationFactor.h>",

            /* ── Our own helper headers ────────────────────────────────
               The first one declares the stand-ins for the Eigen types
               GTSAM uses by value.  The second one declares the
               helpers that stand in for the member function templates
               of GTSAM's own classes -- the "add" of a factor graph
               and the "insert" and "at" of a Values -- which JavaCPP
               cannot bind.  They come last so that everything they
               refer to has already been parsed. */
            "<gtsam_opaque.h>",
            "<gtsam_helper.h>",
        },
        define = {
            /* GTSAM's own visibility macro.  On macOS it expands to
               __attribute__((visibility("default"))), which the parser
               cannot use, so it is made to expand to nothing. */
            "GTSAM_EXPORT",
            "GTSAM_EXTERN_EXPORT",
        },
        /* The JNI shim calls into GTSAM, so it has to be linked
           against the library.  On Linux the real file is
           libgtsam.so.4.2.0 with libgtsam.so.4 and libgtsam.so as
           symlinks; scripts/stage_gtsam.sh normalises the SONAMEs and adds
           an $ORIGIN rpath, so the plain "gtsam" name resolves at link time
           against the staged copy. */
        link = "gtsam",
        /* ★ Preload the runtime dependencies of libgtsam ★
           libgtsam.so links against the Boost runtime libraries and the
           bundled Metis, and it refers to them through $ORIGIN.  The loader
           extracts a library from the jar into its cache directory and loads
           it from there, so only the one library it loads itself ends up next
           to the JNI shim: the dependencies are not extracted, and the
           $ORIGIN lookup cannot find them.

           The names listed here are the ones the loader uses, without the
           "lib" prefix and the ".so" suffix.  Listing them makes the loader
           extract and load them first, so that they sit in the cache
           directory next to the shim, where the $ORIGIN lookup finds them. */
        preload = {
            "gtsam",
            "metis-gtsam",
            "boost_serialization",
            "boost_filesystem",
            "boost_timer",
            "boost_chrono",
            "boost_date_time",
            "boost_atomic",
            "boost_thread",
        }
    ),
    @Platform(
        value = {
            /* The Eigen version GTSAM was compiled against. */
            "define GTSAM_EIGEN_VERSION=0.322",
        }
    )
})
public class gtsam implements LoadEnabled, InfoMapper {

    @Override
    public void init(ClassProperties properties) {
        // Preload the runtime dependencies of libgtsam, so that the
        // loader extracts them into its cache directory next to the
        // JNI shim.  Without them, the @loader_path references of
        // libgtsam point at files that are not there.
        List<String> preload = properties.get("platform.preload");
        String platform = properties.getProperty("platform", "");
        String[] libraries = {
            "gtsam.4.2.0",
            "boost_serialization",
            "boost_filesystem",
            "boost_thread",
            "boost_date_time",
            "boost_timer",
            "boost_chrono",
            "boost_container",
            "boost_atomic",
            "metis-gtsam",
        };
        for (String library : libraries) {
            if (!preload.contains(library)) {
                preload.add(library);
            }
        }
    }

    @Override
    public void map(InfoMap infoMap) {
        /* ── The types that are returned by value ─────────────────────
           JavaCPP allocates the return value of a method that returns
           a class by value with

               rptr = new (std::nothrow) T(...);

           If the type of the return value is unknown to the parser,
           T comes out as "void", and the C++ compiler rejects the
           allocation of an object of an incomplete type.  The types
           below are the ones that are handed out by value, and each
           of them is mapped onto the C++ type it stands for, so that
           the generated code names a complete type.

           These mappings come first, because InfoMap.getFirst() hands
           back the *first* entry that matches a type name, so a later
           entry for the same name would never be reached. */
        String[][] byValue = {
            /* The elimination function of the Bayes trees and of the
               factor graphs is a std::function that is returned by
               value:

                   typedef std::function<EliminationResult(
                       const FactorGraphType&, const Ordering&)> Eliminate;

               It is a nested typedef of the base class
               EliminateableFactorGraph, so the parser resolves it
               through the template argument of the base. */
            { "gtsam::EliminateableFactorGraph<gtsam::GaussianFactorGraph>::Eliminate",
              "std::function<gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph&, const gtsam::Ordering&)>" },
            { "gtsam::GaussianFactorGraph::Eliminate",
              "std::function<gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph&, const gtsam::Ordering&)>" },
            { "gtsam::Eliminate",
              "std::function<gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph&, const gtsam::Ordering&)>" },
            { "Eliminate",
              "std::function<gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph&, const gtsam::Ordering&)>" },

            /* The blocks of the Jacobian of a factor are Eigen
               expressions that are returned by value:

                   typedef VerticalBlockMatrix::Block ABlock;
                   typedef VerticalBlockMatrix::constBlock constABlock;

               They have to be named by their full Eigen type, because
               the shim allocates them with

                   new (std::nothrow) T(...);

               and a typedef that lives inside a class is not a type
               that can be named from outside of it. */
            { "gtsam::JacobianFactor::ABlock", "Eigen::Block<gtsam::Matrix>" },
            { "gtsam::JacobianFactor::constABlock", "Eigen::Block<const gtsam::Matrix>" },
            { "gtsam::GaussianFactor::ABlock", "Eigen::Block<gtsam::Matrix>" },
            { "gtsam::GaussianFactor::constABlock", "Eigen::Block<const gtsam::Matrix>" },
            { "gtsam::GaussianConditional::ABlock", "Eigen::Block<gtsam::Matrix>" },
            { "gtsam::GaussianConditional::constABlock", "Eigen::Block<const gtsam::Matrix>" },
            { "gtsam::GaussianDensity::ABlock", "Eigen::Block<gtsam::Matrix>" },
            { "gtsam::GaussianDensity::constABlock", "Eigen::Block<const gtsam::Matrix>" },

            /* The factors hand out the noise model they were built
               with, by value.  Their peer class is the class of the
               noise model itself -- not "Pointer", because the noise
               models are real classes that the Java code instantiates
               (through their named constructors) and hands to the
               factors. */
            { "gtsam::noiseModel::Base", "gtsam::noiseModel::Base", "Base" },
            { "gtsam::noiseModel::Diagonal", "gtsam::noiseModel::Diagonal", "Diagonal" },
            { "gtsam::noiseModel::Gaussian", "gtsam::noiseModel::Gaussian", "Gaussian" },
            { "gtsam::noiseModel::Isotropic", "gtsam::noiseModel::Isotropic", "Isotropic" },
            { "gtsam::noiseModel::Unit", "gtsam::noiseModel::Unit", "Unit" },
            { "gtsam::noiseModel::Robust", "gtsam::noiseModel::Robust", "RobustModel" },
            { "gtsam::noiseModel::Constrained", "gtsam::noiseModel::Constrained", "Constrained" },

            /* The damping of the Hessian factors.  It is a nested
               typedef of the factor graph:

                   typedef std::function<void(
                       const boost::shared_ptr<HessianFactor>&)> Dampen;

               and it is passed by value with a default value of
               "nullptr". */
            { "gtsam::NonlinearFactorGraph::Dampen",
              "std::function<void(const boost::shared_ptr<gtsam::HessianFactor>&)>" },
            { "gtsam::Dampen",
              "std::function<void(const boost::shared_ptr<gtsam::HessianFactor>&)>" },
            { "Dampen",
              "std::function<void(const boost::shared_ptr<gtsam::HessianFactor>&)>" },

            /* The bias of the preintegrators. */
            { "gtsam::imuBias::ConstantBias", "gtsam::imuBias::ConstantBias", "ConstantBias" },

            /* The parameters of the optimizers, which are taken by
               const reference with a default value. */
            { "gtsam::LevenbergMarquardtParams", "gtsam::LevenbergMarquardtParams" },
            { "gtsam::GaussNewtonParams", "gtsam::GaussNewtonParams" },
            { "gtsam::DoglegParams", "gtsam::DoglegParams" },
            { "gtsam::NonlinearOptimizerParams", "gtsam::NonlinearOptimizerParams" },
            { "gtsam::ISAM2Params", "gtsam::ISAM2Params" },
            { "gtsam::ISAM2DoglegParams", "gtsam::ISAM2DoglegParams" },
            { "gtsam::ISAM2GaussNewtonParams", "gtsam::ISAM2GaussNewtonParams" },
            { "gtsam::ISAM2UpdateParams", "gtsam::ISAM2UpdateParams" },
            { "gtsam::PreintegrationParams", "gtsam::PreintegrationParams", "PreintegrationParams" },
            { "gtsam::PreintegratedRotationParams", "gtsam::PreintegratedRotationParams", "PreintegratedRotationParams" },

            /* The elimination function of the optimiser parameters.  It
               is a std::function that is returned by value, and the
               shim allocates the return value with

                   rptr = new (std::nothrow) T(...);

               so T has to name a complete type. */
            { "gtsam::GaussianFactorGraph::Eliminate",
              "std::function<gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph&, const gtsam::Ordering&)>" },

            /* The Eigen blocks of the navigation state.  The methods
               dP(), dR() and dV() return a block of a Vector9, which
               is an Eigen expression template.  The shim allocates
               the return value by value, so the type has to name the
               Eigen expression, not a "double". */
            { "gtsam::NavState::Vector9", "Eigen::Matrix<double,9,1>" },
            { "gtsam::Vector9", "Eigen::Matrix<double,9,1>" },
        };
        for (String[] b : byValue) {
            infoMap.put(new Info(b[0])
                    .cppTypes(b[1])
                    .pointerTypes(b.length > 2 ? b[2] : "Pointer")
                    .cast());
        }

        /* The bias of the preintegrators.  The default value of the
           parameter is spelled

               const imuBias::ConstantBias& biasHat = imuBias::ConstantBias());

           JavaCPP turns the default value into the "nullValue" of the
           parameter, and it qualifies the *name* of the default value
           but not the *argument* inside it, so the generated Java
           reads

               @ByRef(nullValue = "gtsam::imuBias::ConstantBias(imuBias::ConstantBias())")

           and the C++ compiler rejects the unqualified inner name with

               error: use of undeclared identifier 'imuBias'

           The mapping of the default value itself fixes the
           qualification of the inner argument. */
        infoMap.put(new Info("gtsam::imuBias::ConstantBias(gtsam::imuBias::ConstantBias())")
                .cppTypes("gtsam::imuBias::ConstantBias")
                .pointerTypes("ConstantBias")
                .cast());

        /* The same, for the verbosity of the optimizers.  The default
           value of the parameter is spelled

               const NonlinearOptimizerParams::Verbosity verbosity =
                   NonlinearOptimizerParams::SILENT);

           and the inner name is not qualified by JavaCPP, so the
           compiler rejects it with

               error: use of undeclared identifier 'NonlinearOptimizerParams'

           The mapping of the default value qualifies the inner
           argument. */
        infoMap.put(new Info("gtsam::NonlinearOptimizerParams::Verbosity(gtsam::NonlinearOptimizerParams::SILENT)")
                .cppTypes("gtsam::NonlinearOptimizerParams::Verbosity")
                .pointerTypes("IntPointer")
                .cast());
        /* The same, for the bare name of the verbosity.  The parser
           qualifies the outer name of the default value but not the
           inner one, and it leaves the outer name bare when the
           typedef it resolves to is a member of a class.  The shim
           then reads

               NonlinearOptimizerParams::Verbosity(
                   gtsam::NonlinearOptimizerParams::SILENT)

           and the C++ compiler rejects the unqualified outer name
           with

               error: use of undeclared identifier 'NonlinearOptimizerParams' */
        infoMap.put(new Info("NonlinearOptimizerParams::Verbosity(gtsam::NonlinearOptimizerParams::SILENT)")
                .cppTypes("gtsam::NonlinearOptimizerParams::Verbosity")
                .pointerTypes("IntPointer")
                .cast());
        /* The verbosity itself, under the bare name that the parser
           resolves it to.  The parameter of

               bool checkConvergence(double relativeErrorTreshold,
                   ..., NonlinearOptimizerParams::Verbosity verbosity
                       = NonlinearOptimizerParams::SILENT);

           comes out as the bare "NonlinearOptimizerParams::Verbosity",
           and the default value that the parser builds for it is
           spelled with that bare name too:

               NonlinearOptimizerParams::Verbosity(
                   gtsam::NonlinearOptimizerParams::SILENT)

           The outer name is not a name that resolves outside of the
           namespace, and the C++ compiler rejects it with

               error: use of undeclared identifier 'NonlinearOptimizerParams'

           The type is named with the full qualification, so that the
           default value names a type that exists. */
        infoMap.put(new Info("NonlinearOptimizerParams::Verbosity")
                .cppTypes("gtsam::NonlinearOptimizerParams::Verbosity")
                .pointerTypes("IntPointer")
                .annotations("@Cast(\"gtsam::NonlinearOptimizerParams::Verbosity*\")"));

        /* The same names, without the namespace qualification.  The
           parser emits the bare name when the typedef it resolves to
           is a member of a class, so the mapping has to be made for
           the bare name as well. */
        String[][] byValueShort = {
            { "LevenbergMarquardtParams", "gtsam::LevenbergMarquardtParams" },
            { "GaussNewtonParams", "gtsam::GaussNewtonParams" },
            { "DoglegParams", "gtsam::DoglegParams" },
            { "NonlinearOptimizerParams", "gtsam::NonlinearOptimizerParams" },
            { "ISAM2Params", "gtsam::ISAM2Params" },
            { "ISAM2DoglegParams", "gtsam::ISAM2DoglegParams" },
            { "ISAM2GaussNewtonParams", "gtsam::ISAM2GaussNewtonParams" },
            { "ISAM2UpdateParams", "gtsam::ISAM2UpdateParams" },
            { "PreintegrationParams", "gtsam::PreintegrationParams", "PreintegrationParams" },
            { "PreintegratedRotationParams", "gtsam::PreintegratedRotationParams", "PreintegratedRotationParams" },
            { "ConstantBias", "gtsam::imuBias::ConstantBias", "ConstantBias" },
            { "Dampen", "std::function<void(const boost::shared_ptr<gtsam::HessianFactor>&)>" },
            { "ABlock", "Eigen::Block<gtsam::Matrix>" },
            { "constABlock", "Eigen::Block<const gtsam::Matrix>" },
        };
        for (String[] b : byValueShort) {
            infoMap.put(new Info(b[0])
                    .cppTypes(b[1])
                    .pointerTypes(b.length > 2 ? b[2] : "Pointer")
                    .cast());
        }

        /* ── Compiler / platform macros ──────────────────────────────
           JavaCPP's preprocessor evaluates #ifdef / #ifndef against the
           InfoMap only -- it does not predefine the usual compiler
           macros.  GTSAM's headers switch on __cplusplus in several
           places, and the C branch would give us the wrong layouts. */
        infoMap.put(new Info("__cplusplus").define(true).cppTypes("201703L"));
        infoMap.put(new Info("__GNUC__").define(true).cppTypes("13"));
        infoMap.put(new Info("__GNUC_MINOR__").define(true).cppTypes("0"));
        infoMap.put(new Info("__clang__").define(true).cppTypes("1"));
        infoMap.put(new Info("__x86_64__").define(true).cppTypes("1"));
        infoMap.put(new Info("__APPLE__").define(true).cppTypes("1"));
        infoMap.put(new Info("__MACH__").define(true).cppTypes("1"));

        /* ── Eigen ───────────────────────────────────────────────────
           Eigen's headers are templates on a fixed-size matrix.  The
           parser has to know that they are templates, otherwise it
           emits a class with the wrong layout.

           Eigen is dense with template metaprogramming (enable_if,
           conditional expressions, SFINAE).  JavaCPP's parser copes
           with the common shapes; the traits below cover the rest.

           The alignment macros matter a lot here: Eigen's
           fixed-size vectorisable types are 16-byte aligned, and if
           the parser believes they are not, the member offsets of
           every struct that contains one come out wrong.  Turning
           the alignment off with EIGEN_DONT_ALIGN keeps the layout
           the same on both sides, because GTSAM's own structs are
           then laid out without the padding. */
        infoMap.put(new Info("EIGEN_MAKE_ALIGNED_OPERATOR_NEW").define(true).cppTypes("").skip());
        /* GTSAM_EXPORT is the visibility attribute that marks a symbol as
           part of the public ABI.  On macOS it expands to
           __attribute__((visibility("default"))), which the parser
           cannot make sense of when it sits in front of a return type,
           so it is defined away here.  The native library was compiled
           with the real macro, so the symbols are exported either way.

           The macro has to *expand to nothing* rather than to an empty
           type name: the parser resolves the type of a declaration by
           looking up its first token, and if that token is an export
           macro with an empty cppTypes, the type comes out empty and
           the declaration is mistaken for a variable instead of a
           function.  Giving the macro a "#define ..." body and marking
           it as skipped makes the tokenizer drop the token entirely. */
        /* The I_NxM / Z_NxM constants.  Their declared type is
           Eigen::MatrixBase<MatrixN>::IdentityReturnType (or
           ConstantReturnType), a dependent type the parser cannot
           resolve; it emits the C++ spelling verbatim, which is not valid
           Java.  They are convenience constants only -- MatrixN::Identity()
           and MatrixN::Zero() produce the same values -- so every
           declaration whose return type is one of those nested typedefs is
           skipped by type rather than by name. */
        infoMap.put(new Info("Eigen::MatrixBase<gtsam::Matrix11>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Matrix11>::IdentityReturnType",
                             "Eigen::MatrixBase<gtsam::Matrix12>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Matrix12>::IdentityReturnType",
                             "Eigen::MatrixBase<gtsam::Matrix15>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Matrix15>::IdentityReturnType",
                             "Eigen::MatrixBase<gtsam::Matrix22>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Matrix22>::IdentityReturnType",
                             "Eigen::MatrixBase<gtsam::Matrix33>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Matrix33>::IdentityReturnType",
                             "Eigen::MatrixBase<gtsam::Matrix44>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Matrix44>::IdentityReturnType",
                             "Eigen::MatrixBase<gtsam::Matrix55>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Matrix55>::IdentityReturnType",
                             "Eigen::MatrixBase<gtsam::Matrix66>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Matrix66>::IdentityReturnType",
                             "Eigen::MatrixBase<gtsam::Vector1>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Vector2>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Vector3>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Vector4>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Vector5>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Vector6>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Vector7>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Vector8>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Vector9>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Vector10>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Vector11>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Vector12>::ConstantReturnType",
                             "Eigen::MatrixBase<gtsam::Vector15>::ConstantReturnType").skip());
        /* The rest of the Z_Nx1 constants.  The macro that defines them
           expands to Eigen::MatrixBase<Eigen::Matrix<double,1,1>>::Constant-
           ReturnType for most N, so they cannot be recognised by their
           declared VectorN type; naming them is the only reliable way. */
        infoMap.put(new Info("gtsam::Z_4x1", "gtsam::Z_5x1", "gtsam::Z_6x1",
                             "gtsam::Z_7x1", "gtsam::Z_8x1", "gtsam::Z_9x1",
                             "gtsam::Z_10x1", "gtsam::Z_11x1", "gtsam::Z_12x1",
                             "gtsam::Z_15x1").skip());
        /* The square I_NxN / Z_NxN identity and zero matrices, same story as
           the vectors above: the declared type is a dependent typedef of
           Eigen::MatrixBase that the parser emits verbatim.  MatrixN::Identity()
           and MatrixN::Zero() give the same values. */
        infoMap.put(new Info("gtsam::I_1x1", "gtsam::Z_1x1", "gtsam::I_2x2", "gtsam::Z_2x2", "gtsam::I_3x3", "gtsam::Z_3x3", "gtsam::I_4x4", "gtsam::Z_4x4", "gtsam::I_5x5", "gtsam::Z_5x5", "gtsam::I_6x6", "gtsam::Z_6x6", "gtsam::I_9x9", "gtsam::Z_9x9", "gtsam::I_7x7", "gtsam::Z_7x7", "gtsam::I_8x8", "gtsam::Z_8x8").skip());
        /* The six-argument-equivalent equality overload of Errors takes a
           tolerance as its third parameter.  The parser keeps the leading
           comment attached to the declaration, so the generated Java line
           starts with a comment and the continuation line that carries the
           second parameter becomes a statement of its own -- which is not
           valid Java.  The two-argument overload below it is bound and is
           what tests use, so the tolerance version is skipped. */
        infoMap.put(new Info("gtsam::equality").skip());
        infoMap.put(new Info("equality").skip(false));
        infoMap.put(new Info("GTSAM_EXPORT").define(true).cppText("#define GTSAM_EXPORT").skip());
        infoMap.put(new Info("GTSAM_EXTERN_EXPORT").define(true).cppText("#define GTSAM_EXTERN_EXPORT").skip());
        /* GTSAM_DEPRECATED marks a few declarations as deprecated.  It
           expands to an attribute, which the parser reads as the
           return type of the declaration that follows, and the shim
           then tries to call it:

               int rval = GTSAM_DEPRECATED;

           The C++ compiler rejects that with

               error: expected expression

           The attribute only produces a compiler warning, so it is
           defined away. */
        infoMap.put(new Info("GTSAM_DEPRECATED").define(true).cppText("#define GTSAM_DEPRECATED").skip());
        /* GTSAM's version of the same macro expands to Eigen's plus a
           "using _eigen_aligned_allocator_trait = void;" declaration.
           The parser reads that "using" as an inheriting-constructor
           declaration, and the base type it derives from is empty,
           which makes it walk off the end of the token list.  The
           declaration only tells Eigen's allocator machinery that the
           type needs no special alignment, which is exactly what
           EIGEN_DONT_ALIGN already does, so it can be dropped. */
        infoMap.put(new Info("GTSAM_MAKE_ALIGNED_OPERATOR_NEW").define(true).cppTypes("").skip());
        infoMap.put(new Info("GTSAM_MAKE_ALIGNED_OPERATOR_NEW_IF").define(true).cppTypes("").skip());
        infoMap.put(new Info("EIGEN_MAX_ALIGN_BYTES").define(true).cppTypes("0"));
        infoMap.put(new Info("EIGEN_MAX_STATIC_ALIGN_BYTES").define(true).cppTypes("0"));
        infoMap.put(new Info("EIGEN_STRONG_INLINE").define(true).cppTypes("inline"));
        infoMap.put(new Info("EIGEN_DEVICE_FUNC").define(true).cppTypes(""));
        infoMap.put(new Info("EIGEN_ALWAYS_INLINE").define(true).cppTypes("inline"));
        infoMap.put(new Info("EIGEN_DONT_ALIGN").define(true).cppTypes("1"));
        infoMap.put(new Info("EIGEN_DEFAULT_DENSE_INDEX_TYPE").define(true).cppTypes("int"));
        infoMap.put(new Info("EIGEN_DEFAULT_ALIGN_BYTES").define(true).cppTypes("0"));
        infoMap.put(new Info("EIGEN_MPL2_ONLY").define(true).cppTypes("1"));
        infoMap.put(new Info("EIGEN_HAS_CXX17_OVERALIGN").define(true).cppTypes("1"));
        infoMap.put(new Info("EIGEN_DONT_VECTORIZE").define(true).cppTypes("1"));
        infoMap.put(new Info("EIGEN_DONT_UNROLL").define(true).cppTypes("1"));
        infoMap.put(new Info("EIGEN_DONT_SSE").define(true).cppTypes("1"));
        infoMap.put(new Info("EIGEN_DONT_AVX").define(true).cppTypes("1"));
        infoMap.put(new Info("EIGEN_NO_DEBUG").define(true).cppTypes("1"));
        infoMap.put(new Info("EIGEN_NO_STATIC_ASSERT").define(true).cppTypes("1"));
        infoMap.put(new Info("EIGEN_USE_MATH_DEFINES").define(true).cppTypes("1"));

        /* Eigen's MKL integration.  These macros are only meaningful
           when Eigen is compiled against Intel's MKL, which GTSAM's
           build was not.  Left undefined, Eigen's own headers pick up
           the values at compile time, and the parser ends up trying to
           resolve "MKL_DOMAIN_BLAS" as a Java constant. */
        infoMap.put(new Info("MKL_DOMAIN_BLAS").define(true).cppTypes("0"));
        infoMap.put(new Info("MKL_DOMAIN_FFT").define(true).cppTypes("0"));
        infoMap.put(new Info("MKL_DOMAIN_LAPACK").define(true).cppTypes("0"));
        infoMap.put(new Info("EIGEN_MKL_DOMAIN_BLAS").define(true).cppTypes("0"));
        infoMap.put(new Info("EIGEN_MKL_DOMAIN_FFT").define(true).cppTypes("0"));
        infoMap.put(new Info("EIGEN_MKL_DOMAIN_LAPACK").define(true).cppTypes("0"));
        /* The MKL_BLAS macro is defined to nothing by Eigen's headers
           when Eigen is not built against MKL.  The parser then sees a
           declaration whose type is empty, which is not valid Java, so
           the macro is skipped entirely. */
        infoMap.put(new Info("MKL_BLAS").skip());
        infoMap.put(new Info("MKL_FFT").skip());
        infoMap.put(new Info("MKL_LAPACK").skip());

        /* Rot3's coordinate mode.  The macro is only used to pick a
           default value inside Rot3 itself, and GTSAM was built with
           the exponential map. */
        infoMap.put(new Info("ROT3_DEFAULT_COORDINATES_MODE").define(true).cppTypes("Rot3::EXPMAP"));

        /* ── GTSAM's own feature macros ──────────────────────────────
           These have to match the values the native library was
           compiled with, because they change the layout of the
           affected classes.  The values here are taken from the
           generated gtsam/config.h of the build tree. */
        infoMap.put(new Info("GTSAM_POSE3_EXPMAP").define(true).cppTypes("1"));
        infoMap.put(new Info("GTSAM_ROT3_EXPMAP").define(true).cppTypes("1"));
        infoMap.put(new Info("GTSAM_USE_QUATERNIONS").define(false));
        infoMap.put(new Info("GTSAM_USE_TBB").define(false));
        infoMap.put(new Info("GTSAM_USE_SYSTEM_EIGEN").define(false));
        infoMap.put(new Info("GTSAM_USE_EIGEN_MKL").define(false));
        infoMap.put(new Info("EIGEN_USE_MKL_ALL").define(false));
        infoMap.put(new Info("GTSAM_DISABLE_NEW_TIMERS").define(false));

        /* ── The macros that the parser cannot tokenise ──────────────
           GTSAM_CONCEPT_TESTABLE_INST and GTSAM_CONCEPT_TESTABLE_TYPE
           use the preprocessor's token-pasting operator (##) inside a
           macro body.  JavaCPP's parser has no token-pasting support
           and dies with "Unexpected token 'EOF'" on them, so they are
           pre-defined here as empty macros: the parser then treats
           them as already defined and never looks at their bodies. */
        infoMap.put(new Info("GTSAM_CONCEPT_TESTABLE_INST")
                .cppText("#define GTSAM_CONCEPT_TESTABLE_INST(T)\n"));
        infoMap.put(new Info("GTSAM_CONCEPT_TESTABLE_TYPE")
                .cppText("#define GTSAM_CONCEPT_TESTABLE_TYPE(T)\n"));

        /* ── boost ───────────────────────────────────────────────────
           GTSAM uses boost::shared_ptr for its factor handles.  The
           parser cannot make sense of the template, so the handles are
           carried as plain pointers. */
        infoMap.put(new Info("boost::shared_ptr").pointerTypes("Pointer").skip());
        infoMap.put(new Info("boost::weak_ptr").pointerTypes("Pointer").skip());
        infoMap.put(new Info("boost::enable_shared_from_this").pointerTypes("Pointer").skip());
        infoMap.put(new Info("boost::serialization").skip());
        infoMap.put(new Info("boost::archive").skip());
        infoMap.put(new Info("boost::filesystem").skip());
        infoMap.put(new Info("boost::system").skip());
        infoMap.put(new Info("boost::timer").skip());
        infoMap.put(new Info("boost::chrono").skip());
        infoMap.put(new Info("boost::thread").skip());
        infoMap.put(new Info("boost::mutex").skip());
        infoMap.put(new Info("boost::numeric::ublas").skip());
        infoMap.put(new Info("boost::dynamic_bitset").skip());

        /* The boost::shared_ptr handles that GTSAM's factor classes
           return.  They are declared as boost::shared_ptr<SomeFactor>,
           and the parser substitutes the template argument, so each
           concrete handle needs its own entry.

           The handles of the *noise models* are mapped onto the peer
           class of the model they point at, and not skipped:  JavaCPP
           wraps a "@SharedPtr" return value into a

               SharedPtrAdapter< T > radapter(...)

           where T is the *pointee*.  If the handle itself is skipped,
           T comes out as "boost::shared_ptr<...>", and the adapter
           cannot be constructed from it. */
        String[][] handles = {
            { "gtsam::NonlinearFactor", "NonlinearFactor" },
            { "gtsam::noiseModel::Base", "Base" },
            { "gtsam::noiseModel::Isotropic", "Isotropic" },
            { "gtsam::noiseModel::Diagonal", "Diagonal" },
            { "gtsam::noiseModel::Gaussian", "Gaussian" },
            { "gtsam::noiseModel::Robust", "RobustModel" },
            { "gtsam::noiseModel::Constrained", "Constrained" },
            { "gtsam::noiseModel::Unit", "Unit" },
            { "gtsam::noiseModel::All", "Null" },
        };
        for (String[] h : handles) {
            infoMap.put(new Info("boost::shared_ptr<" + h[0] + ">")
                    .pointerTypes(h[1])
                    .annotations("@SharedPtr"));
        }

        /* The clone() and negate() methods of the linear factors return a
           "GaussianFactor::shared_ptr", which is a shared pointer to a
           GaussianFactor.  The method has to return the GaussianFactor
           class itself, so that the return types of the overriding methods
           agree.

           The handle is dealt with further down, together with the
           handles of all the other classes. */

        /* The "This" typedef of a class is the class itself.  GTSAM
           declares it as "typedef NonlinearFactor This;" inside the
           class, which makes it a *protected* member, and the generated
           shim then refers to "gtsam::NonlinearFactor::This", which no
           code outside the class may name.  The parser resolves the
           typedef to the enclosing class, so it has to be mapped back
           onto the class itself.

           The same holds for the factors, whose "This" typedef names
           their own instantiation, e.g. "typedef PriorFactor<VALUE> This"
           inside PriorFactor. */
        String[][] thisTypes = {
            { "gtsam::Factor", "Factor" },
            { "gtsam::NonlinearFactor", "NonlinearFactor" },
            { "gtsam::GaussianFactor", "GaussianFactor" },
            { "gtsam::GaussianFactorGraph", "GaussianFactorGraph" },
            { "gtsam::JacobianFactor", "JacobianFactor" },
            { "gtsam::GaussianConditional", "GaussianConditional" },
            { "gtsam::Values", "Values" },
            { "gtsam::VectorValues", "VectorValues" },
            { "gtsam::NonlinearFactorGraph", "NonlinearFactorGraph" },
            { "gtsam::VariableIndex", "VariableIndex" },
            { "gtsam::Ordering", "Ordering" },
        };
        for (String[] t : thisTypes) {
            infoMap.put(new Info(t[0] + "::This")
                    .cppTypes(t[0])
                    .pointerTypes(t[1])
                    .cast());
        }

        /* ── The "shared_ptr" handle of each class ───────────────────
           Nearly every GTSAM class declares a handle to itself:

               typedef boost::shared_ptr<This> shared_ptr;

           The "This" typedef of the class is protected, and the handle
           is a member of the class as well, so the parser emits the
           bare name "shared_ptr" for the return type of clone() and
           rekey().  That name does not denote any type in the
           generated shim, so the handle has to be mapped onto the
           boost::shared_ptr it stands for.

           The Java type of the handle is the class the handle points
           to, and the "@SharedPtr" annotation is the one JavaCPP uses
           for a shared pointer: it makes the shim hand the shared
           pointer over as a handle, instead of copying the pointee.

           Both have to be spelled out here, because the entry for the
           class replaces the one for "boost::shared_ptr" that would
           otherwise have provided the annotation. */
        for (String[] t : thisTypes) {
            infoMap.put(new Info(t[0] + "::shared_ptr")
                    .cppTypes("boost::shared_ptr<" + t[0] + " >")
                    .valueTypes(t[1])
                    .pointerTypes(t[1])
                    .annotations("@SharedPtr"));
        }

        /* ── Eigen types ─────────────────────────────────────────────
           GTSAM passes Eigen's fixed-size matrices and vectors by
           value in a large number of places.  JavaCPP cannot represent
           them as Java objects, so each one is mapped onto the
           matching primitive pointer type: the memory layout is
           identical (a dense, row-major, contiguous block of
           doubles/floats), so the pointer can be handed straight to
           the native code.

           The "cppTypes" entry keeps the C++ name in the generated
           source, so the shim compiles against the real Eigen
           declarations. */
        String[][] eigen = {
            // { "Eigen type", "JavaCPP pointer type" }
            { "Eigen::Vector2d", "DoublePointer" },
            { "Eigen::Vector3d", "DoublePointer" },
            { "Eigen::Vector4d", "DoublePointer" },
            { "Eigen::Vector6d", "DoublePointer" },
            { "Eigen::VectorXd", "DoublePointer" },
            { "Eigen::Matrix2d", "DoublePointer" },
            { "Eigen::Matrix3d", "DoublePointer" },
            { "Eigen::Matrix4d", "DoublePointer" },
            { "Eigen::Matrix6d", "DoublePointer" },
            { "Eigen::MatrixXd", "DoublePointer" },
            { "Eigen::Vector2f", "FloatPointer" },
            { "Eigen::Vector3f", "FloatPointer" },
            { "Eigen::Vector4f", "FloatPointer" },
            { "Eigen::Vector6f", "FloatPointer" },
            { "Eigen::VectorXf", "FloatPointer" },
            { "Eigen::Matrix2f", "FloatPointer" },
            { "Eigen::Matrix3f", "FloatPointer" },
            { "Eigen::Matrix4f", "FloatPointer" },
            { "Eigen::Matrix6f", "FloatPointer" },
            { "Eigen::MatrixXf", "FloatPointer" },
            { "Eigen::Matrix2Xi", "IntPointer" },
            { "Eigen::Matrix3Xi", "IntPointer" },
            { "Eigen::Matrix4Xi", "IntPointer" },
            { "Eigen::MatrixXi", "IntPointer" },
            { "Eigen::VectorXi", "IntPointer" },
            { "Eigen::Vector9", "DoublePointer" },
            { "Eigen::VectorXi", "IntPointer" },
        };
        /* Eigen's expression templates.  GTSAM passes these by reference
           in a handful of the noise-model accessors, so they show up in
           the generated signatures as "Eigen::Block<gtsam::Vector>" and
           friends.  They are not real types JavaCPP can instantiate, but
           they all boil down to a pointer to the underlying scalars. */
        String[][] eigenExpr = {
            { "Eigen::Block<gtsam::Vector>", "DoublePointer" },
            { "Eigen::Block<gtsam::Vector9,3,1>", "DoublePointer" },
            { "Eigen::Block<gtsam::Matrix>", "DoublePointer" },
            { "Eigen::Block<const gtsam::Matrix>", "DoublePointer" },
            { "Eigen::Ref<gtsam::Vector>", "DoublePointer" },
            { "Eigen::Ref<gtsam::Matrix>", "DoublePointer" },
            { "Eigen::Map<gtsam::Vector>", "DoublePointer" },
            { "Eigen::Map<gtsam::Matrix>", "DoublePointer" },
            { "Eigen::Matrix<double,1,1>", "DoublePointer" },
            { "Eigen::Matrix<double,2,1>", "DoublePointer" },
            { "Eigen::Matrix<double,3,1>", "DoublePointer" },
            { "Eigen::Matrix<double,4,1>", "DoublePointer" },
            { "Eigen::Matrix<double,2,2>", "DoublePointer" },
            { "Eigen::Matrix<double,3,3>", "DoublePointer" },
            { "Eigen::Matrix<double,4,4>", "DoublePointer" },
            { "Eigen::Matrix<double,5,1>", "DoublePointer" },
            { "Eigen::Matrix<double,6,1>", "DoublePointer" },
            { "Eigen::Matrix<double,6,6>", "DoublePointer" },
            { "Eigen::Matrix<double,7,7>", "DoublePointer" },
            { "Eigen::Matrix<double,9,1>", "DoublePointer" },
            { "Eigen::Matrix<double,9,3>", "DoublePointer" },
            { "Eigen::Matrix<double,9,9>", "DoublePointer" },
        };
        for (String[] e : eigen) {
            infoMap.put(new Info(e[0])
                    .cppTypes(e[0])
                    .pointerTypes(e[1])
                    .cast()
                    .cast());
        }
        for (String[] e : eigenExpr) {
            infoMap.put(new Info(e[0])
                    .cppTypes(e[0])
                    .pointerTypes(e[1])
                    .cast()
                    .cast());
        }

        /* ── The Eigen types inside std::pair / std::vector.  The parser
           substitutes the element type by the "cppTypes" of its Info
           entry before it looks the container up, so the Eigen name
           survives the substitution and the container is looked up
           under the full name. */
        infoMap.put(new Info("std::vector<Eigen::Vector3d>")
                .pointerTypes("Vector3dVector").define());
        infoMap.put(new Info("std::vector<Eigen::Vector2d>")
                .pointerTypes("Vector2dVector").define());
        infoMap.put(new Info("std::vector<Eigen::VectorXd>")
                .pointerTypes("VectorXdVector").define());
        infoMap.put(new Info("std::vector<Eigen::Matrix3d>")
                .pointerTypes("Matrix3dVector").define());
        infoMap.put(new Info("std::vector<Eigen::Matrix4d>")
                .pointerTypes("Matrix4dVector").define());
        infoMap.put(new Info("std::vector<Eigen::MatrixXd>")
                .pointerTypes("MatrixXdVector").define());

        /* ── The std::pair returns of GTSAM ──────────────────────────
           Several methods hand back a pair of Eigen matrices or
           vectors, for instance

               std::pair<Matrix,Vector> jacobian() const;

           A pair of Eigen types cannot be passed by value across the
           JNI boundary, so the pair is carried as an opaque pointer.
           The pointer has to name the C++ type of the pair, so that
           the shim can allocate one and hand it over. */
        String[][] pairs = {
            { "gtsam::Matrix", "gtsam::Vector" },
            { "gtsam::Vector", "gtsam::Vector" },
            { "gtsam::Vector", "gtsam::Matrix" },
            { "gtsam::Vector", "double" },
            { "double", "gtsam::Vector" },
        };
        for (String[] p : pairs) {
            for (String sep : new String[] { ",", ", " }) {
                String type = "std::pair<" + p[0] + sep + p[1] + ">";
                infoMap.put(new Info(type)
                        .pointerTypes("Pointer")
                        .cast());
            }
        }

        /* ── The std::map returns of GTSAM ──────────────────────────
           A few methods hand back a map of Eigen matrices, for
           instance

               std::map<Key,Matrix> hessianBlockDiagonal() const;

           Like the pairs above, the map cannot be passed by value
           across the JNI boundary, and is carried as an opaque
           pointer that names the C++ type of the map. */
        String[][] maps = {
            { "gtsam::Key", "gtsam::Matrix" },
            { "gtsam::Key", "gtsam::Vector" },
            { "gtsam::Key", "gtsam::DenseIndex" },
            { "gtsam::Key", "size_t" },
        };
        for (String[] m : maps) {
            for (String sep : new String[] { ",", ", " }) {
                String type = "std::map<" + m[0] + sep + m[1] + ">";
                infoMap.put(new Info(type)
                        .pointerTypes("Pointer")
                        .cast());
            }
        }

        /* ── The sparse Jacobian of GaussianFactorGraph ──────────────
           The sparse Jacobian is a vector of triples:

               std::vector<std::tuple<int, int, double> > sparseJacobian() const;

           A tuple of three scalars cannot be passed by value across
           the JNI boundary, and neither can a vector of them, so both
           are carried as opaque pointers that name the C++ type. */
        infoMap.put(new Info("std::tuple<int,int,double>")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("std::vector<std::tuple<int,int,double> >")
                .pointerTypes("Pointer")
                .cast());

        /* ── GTSAM's templated factor classes ───────────────────────
           The factor classes are templates on the variable type:
           PriorFactor<VALUE>, BetweenFactor<VALUE>, etc.  The native
           library only exports the instantiations GTSAM itself uses,
           and those are the ones that matter for SLAM.  Each one is
           given its own Info entry so that the parser produces a
           distinct Java class per instantiation.

           The "cast" makes the generated shim pass the concrete
           C++ type to the native function, so the linker finds the
           exported symbol. */
        String[][] factors = {
            // { "template", "value type" }
            { "gtsam::PriorFactor", "gtsam::Pose2", "VALUE" },
            { "gtsam::PriorFactor", "gtsam::Pose3", "VALUE" },
            { "gtsam::PriorFactor", "gtsam::Point2", "VALUE" },
            { "gtsam::PriorFactor", "gtsam::Point3", "VALUE" },
            { "gtsam::BetweenFactor", "gtsam::Pose2", "VALUE" },
            { "gtsam::BetweenFactor", "gtsam::Pose3", "VALUE" },
            { "gtsam::BearingFactor", "gtsam::Pose2", "POSE" },
            { "gtsam::BearingFactor", "gtsam::Pose3", "POSE" },
            { "gtsam::BearingRangeFactor", "gtsam::Pose2", "POSE" },
            { "gtsam::BearingRangeFactor", "gtsam::Pose3", "POSE" },
            { "gtsam::RangeFactor", "gtsam::Pose2", "POSE" },
            { "gtsam::RangeFactor", "gtsam::Pose3", "POSE" },
            { "gtsam::PoseRotationPrior", "gtsam::Pose2", "POSE" },
            { "gtsam::PoseRotationPrior", "gtsam::Pose3", "POSE" },
            { "gtsam::PoseTranslationPrior", "gtsam::Pose2", "POSE" },
            { "gtsam::PoseTranslationPrior", "gtsam::Pose3", "POSE" },
            { "gtsam::FrobeniusFactor", "gtsam::Pose3", "POSE" },
            /* ReferenceFrameFactor is a template on the point type and
               on the transform type, so it needs both. */
            { "gtsam::ReferenceFrameFactor", "gtsam::Point3,gtsam::Pose3", "POINT,TRANSFORM" },
        };
        for (String[] f : factors) {
            String name = f[0] + "<" + f[1] + ">";
            // Each instantiation gets its own Java peer class.  The name
            // has to be a real class name and not "Pointer": the parser
            // drops any declaration whose type resolves to Pointer, and
            // the shared_ptr handle of the factor needs a class it can
            // point at.
            String shortName = f[0].substring(f[0].lastIndexOf(':') + 1);
            String valueName = f[1].substring(f[1].lastIndexOf(':') + 1);
            String javaName = shortName + valueName;
            /* The base is set explicitly: the factor templates derive
               from NoiseModelFactorN, which is skipped above, and the
               Parser drops a class whose base list holds a skipped type
               unless the class has a base of its own. */
            infoMap.put(new Info(name)
                    .cppTypes(name)
                    .valueTypes(javaName)
                    .pointerTypes(javaName)
                    .cast()
                    .base("Pointer")
                    .define());
            /* The members are parsed with the template parameters still in
               place, so a parameter such as "const VALUE& measured" comes
               out as the bare identifier VALUE, which is not a Java type.
               Each parameter is defined as the C++ type it stands for in
               this instantiation, so the generated Java uses the peer
               class instead. */
            String[] params = f[2] != null ? f[2].split(",") : new String[0];
            String[] args = f[1].split(",");
            for (int i = 0; i < params.length && i < args.length; i++) {
                infoMap.put(new Info(params[i].trim())
                        .cppTypes(args[i].trim())
                        .pointerTypes(args[i].trim().substring(args[i].trim().lastIndexOf(':') + 1))
                        .define());
            }
        }

        /* The shared_ptr handles that go with the factors above. */
        for (String[] f : factors) {
            String name = "boost::shared_ptr<" + f[0] + "<" + f[1] + "> >";
            infoMap.put(new Info(name)
                    .pointerTypes("Pointer")
                    .cast()
                    .skip());
        }

        /* ── The per-class "shared_ptr" typedefs ────────────────────
           Most GTSAM classes declare a handle to themselves:

               typedef boost::shared_ptr<Gaussian> shared_ptr;

           The typedef is a member of the class, so the parser turns
           the return type of the named constructors into a bare
           "shared_ptr", which does not name any type in the generated
           shim.  Each of the typedefs is therefore mapped onto the
           handle of the class it names.

           The handle is mapped onto the peer class of the pointee,
           and is *not* skipped:  JavaCPP wraps a "@SharedPtr" return
           value into a

               SharedPtrAdapter< T > radapter(...)

           where T is the pointee.  A skipped handle would make T come
           out as "boost::shared_ptr<...>", which the adapter cannot
           be constructed from. */
        String[][] sharedPtrs = {
            { "gtsam::noiseModel::Base", "Base" },
            { "gtsam::noiseModel::Gaussian", "Gaussian" },
            { "gtsam::noiseModel::Diagonal", "Diagonal" },
            { "gtsam::noiseModel::Constrained", "Constrained" },
            { "gtsam::noiseModel::Isotropic", "Isotropic" },
            { "gtsam::noiseModel::Unit", "Unit" },
            { "gtsam::noiseModel::Robust", "RobustModel" },
            { "gtsam::GaussianConditional", "GaussianConditional" },
            { "gtsam::GaussianFactor", "GaussianFactor" },
            { "gtsam::GaussianFactorGraph", "GaussianFactorGraph" },
            { "gtsam::GaussianBayesNet", "GaussianBayesNet" },
            { "gtsam::GaussianBayesTree", "GaussianBayesTree" },
            { "gtsam::ConjugateGradientSolver", "ConjugateGradientSolver" },
            { "gtsam::noiseModel::mEstimator::Base", "MEstimatorBase" },
            /* The robust model of a robust noise model is a shared
               pointer to the base class of the m-estimators.  The
               parser cannot name the shared pointer, so it carries a
               plain "void*", and the shim dereferences it:

                   Robust::Create(*(const void*)ptr0, *(const void*)ptr1)

               which the C++ compiler rejects with

                   error: ISO C++ does not allow indirection on operand
                          of type 'const void *'

               The pointer is named as the shared pointer it is. */
            { "boost::shared_ptr<gtsam::noiseModel::mEstimator::Base>",
              "boost::shared_ptr<gtsam::noiseModel::mEstimator::Base>" },
            { "boost::shared_ptr<gtsam::noiseModel::mEstimator::Base> const&",
              "boost::shared_ptr<gtsam::noiseModel::mEstimator::Base>" },
            { "gtsam::noiseModel::mEstimator::Base::shared_ptr",
              "boost::shared_ptr<gtsam::noiseModel::mEstimator::Base>" },
            { "gtsam::noiseModel::mEstimator::Null", "Null" },
            { "gtsam::noiseModel::mEstimator::Fair", "Fair" },
            { "gtsam::noiseModel::mEstimator::Huber", "Huber" },
            { "gtsam::noiseModel::mEstimator::Cauchy", "Cauchy" },
            { "gtsam::noiseModel::mEstimator::Tukey", "Tukey" },
            { "gtsam::noiseModel::mEstimator::Welsch", "Welsch" },
            { "gtsam::noiseModel::mEstimator::GemanMcClure", "GemanMcClure" },
            { "gtsam::noiseModel::mEstimator::DCS", "DCS" },
            { "gtsam::noiseModel::mEstimator::L2WithDeadZone", "L2WithDeadZone" },
        };
        for (String[] s : sharedPtrs) {
            String handle = "boost::shared_ptr<" + s[0] + ">";
            infoMap.put(new Info(s[0] + "::shared_ptr")
                    .cppTypes(handle)
                    .pointerTypes(s[1])
                    .annotations("@SharedPtr"));
        }

        /* ── The protected handles of the robust noise model ─────────
           The robust noise model keeps two handles as members, and
           they are named through protected nested typedefs:

               protected:
                 typedef mEstimator::Base RobustModel;
                 typedef noiseModel::Base NoiseModel;

                 Robust(const RobustModel::shared_ptr robust,
                        const NoiseModel::shared_ptr noise);

           The parser cannot resolve the nested names of the
           protected typedefs, so the parameters come out as the bare
           "RobustModel::shared_ptr" and "NoiseModel::shared_ptr",
           and the shim dereferences them as void pointers:

               Robust::Create(*(const void*)ptr0, *(const void*)ptr1)

           which the C++ compiler rejects with

               error: ISO C++ does not allow indirection on operand
                      of type 'const void *'

           The handles are named as the shared pointers they are, so
           that the shim hands them over as adapters. */
        String[][] robustHandles = {
            { "RobustModel::shared_ptr",
              "boost::shared_ptr<gtsam::noiseModel::mEstimator::Base>", "MEstimatorBase" },
            { "NoiseModel::shared_ptr",
              "boost::shared_ptr<gtsam::noiseModel::Base>", "Base" },
        };
        for (String[] r : robustHandles) {
            infoMap.put(new Info(r[0])
                    .cppTypes(r[1])
                    .pointerTypes(r[2])
                    .annotations("@SharedPtr"));
        }

        /* ── The GTSAM geometry types ───────────────────────────────
           These are not templates in the exported instantiations
           (Point2, Point3, Rot2, Rot3, Pose2, Pose3, ...), so the
           parser handles them on its own.  Only the Eigen members
           need the mappings above. */

        /* ── Types that the parser cannot make sense of ───────────── */

        /* The container wrappers of GTSAM (FastList, FastSet, FastMap)
           and the Eigen expression templates they are built on.  The
           parser resolves them to a name such as "FastList" or
           "Eigen__VectorBlock", but cannot produce a class for them,
           because the element type is itself a template that GTSAM
           only declares through a chain of typedefs.  They are carried
           as opaque pointers: the Java API never unpacks them, it only
           passes them back to the native code. */
        String[][] opaque = {
            // { "C++ type", "JavaCPP pointer type" }
            { "gtsam::Errors", "Pointer" },
            { "gtsam::KeyList", "Pointer" },
            { "gtsam::KeySet", "Pointer" },
            { "gtsam::KeyMap", "Pointer" },
            { "gtsam::SubVector", "DoublePointer" },
            { "gtsam::ConstSubVector", "DoublePointer" },
            { "gtsam::Point2Pair", "Pointer" },
            { "gtsam::Point3Pair", "Pointer" },
            { "gtsam::SO3", "Pointer" },
            { "gtsam::IOFormat", "Pointer" },
            { "gtsam::Verbosity", "Pointer" },
            { "Eigen::MatrixBase<gtsam::Vector>::ConstantReturnType", "DoublePointer" },
            { "Eigen::MatrixBase<gtsam::Vector>::IdentityReturnType", "DoublePointer" },
            { "Eigen::MatrixBase<gtsam::Matrix>::ConstantReturnType", "DoublePointer" },
            { "Eigen::MatrixBase<gtsam::Matrix>::IdentityReturnType", "DoublePointer" },
            { "Eigen::VectorBlock<gtsam::Vector>", "DoublePointer" },
            { "Eigen::VectorBlock<const gtsam::Vector>", "DoublePointer" },
            { "std::list<gtsam::Vector>", "Pointer" },
            { "std::list<double>", "DoubleVector" },
        };
        for (String[] o : opaque) {
            infoMap.put(new Info(o[0])
                    .pointerTypes(o[1])
                    .cast()
                    .skip());
        }

        /* The bare template names, without arguments.  The parser
           sometimes resolves a type to the template's name alone
           ("FastList", "std__pair"), in which case the entry above is
           not found. */
        String[][] opaqueTemplates = {
            { "gtsam::FastList", "Pointer" },
            { "gtsam::FastSet", "Pointer" },
            { "gtsam::FastMap", "Pointer" },
            { "FastList", "Pointer" },
            { "FastSet", "Pointer" },
            { "FastMap", "Pointer" },
            { "std::list", "Pointer" },
            { "std::initializer_list", "Pointer" },
            { "std::vector", "Pointer" },
            { "Eigen::VectorBlock", "DoublePointer" },
            { "Eigen::MatrixBase", "DoublePointer" },
            { "Eigen::MatrixBase<gtsam::Vector>", "DoublePointer" },
            { "Eigen::MatrixBase<gtsam::Matrix>", "DoublePointer" },
            { "std::mt19937", "Pointer" },
            { "std::minstd_rand", "Pointer" },
        };
        for (String[] o : opaqueTemplates) {
            infoMap.put(new Info(o[0])
                    .pointerTypes(o[1])
                    .cast()
                    .skip());
        }

        /* ── GTSAM's own typedefs ────────────────────────────────────
           GTSAM's Key is a uint64.  The parser resolves the typedef to
           the name "Key" and looks for a class of that name, which does
           not exist: the value is carried as a long. */
        infoMap.put(new Info("gtsam::Key").valueTypes("long").pointerTypes("CLongPointer"));
        infoMap.put(new Info("Key").valueTypes("long").pointerTypes("CLongPointer"));

        /* Point2 and Point3 are typedefs of Eigen's fixed-size vectors.
           They are carried as pointers to their data, like the other
           Eigen types. */
        infoMap.put(new Info("gtsam::Point2").pointerTypes("DoublePointer").cast().skip());
        infoMap.put(new Info("gtsam::Point3").pointerTypes("DoublePointer").cast().skip());
        infoMap.put(new Info("gtsam::Vector2").pointerTypes("DoublePointer").cast().skip());
        infoMap.put(new Info("gtsam::Vector3").pointerTypes("DoublePointer").cast().skip());
        /* Velocity3 is Vector3, and ChartJacobian is an
           OptionalJacobian, i.e. a fixed-size matrix of doubles. */
        infoMap.put(new Info("gtsam::Velocity3").pointerTypes("DoublePointer").cast().skip());
        infoMap.put(new Info("Velocity3").pointerTypes("DoublePointer").cast().skip());
        infoMap.put(new Info("gtsam::ChartJacobian").pointerTypes("DoublePointer").cast().skip());
        infoMap.put(new Info("ChartJacobian").pointerTypes("DoublePointer").cast().skip());
        infoMap.put(new Info("gtsam::MatrixX2d").pointerTypes("DoublePointer").cast().skip());
        infoMap.put(new Info("Eigen::MatrixX2d").pointerTypes("DoublePointer").cast().skip());
        infoMap.put(new Info("Eigen::IOFormat").pointerTypes("Pointer").cast().skip());
        infoMap.put(new Info("gtsam::OrderingType").pointerTypes("Pointer").cast().skip());
        infoMap.put(new Info("OrderingType").pointerTypes("Pointer").cast().skip());

        /* The reweighting strategy of the robust noise models is the
           nested enum "ReweightScheme { Scalar, Block }" of
           gtsam::noiseModel::mEstimator::Base.  It is passed by value,
           so it has to be carried as an int; the "Block" enumerator is
           the default value of the corresponding parameters, and the
           parser writes it into the generated shim as the default of a
           by-value parameter. */
        infoMap.put(new Info("gtsam::noiseModel::mEstimator::ReweightScheme")
                .cppTypes("gtsam::noiseModel::mEstimator::Base::ReweightScheme")
                .valueTypes("int")
                .pointerTypes("@Cast(\"gtsam::noiseModel::mEstimator::Base::ReweightScheme*\") Pointer")
                .cast()
                .cast());
        infoMap.put(new Info("gtsam::noiseModel::mEstimator::Base::ReweightScheme")
                .cppTypes("gtsam::noiseModel::mEstimator::Base::ReweightScheme")
                .valueTypes("int")
                .pointerTypes("@Cast(\"gtsam::noiseModel::mEstimator::Base::ReweightScheme*\") Pointer")
                .cast()
                .cast());
        infoMap.put(new Info("gtsam::ReweightScheme")
                .cppTypes("gtsam::noiseModel::mEstimator::Base::ReweightScheme")
                .valueTypes("int")
                .pointerTypes("@Cast(\"gtsam::noiseModel::mEstimator::Base::ReweightScheme*\") Pointer")
                .cast()
                .cast());
        infoMap.put(new Info("ReweightScheme")
                .cppTypes("gtsam::noiseModel::mEstimator::Base::ReweightScheme")
                .valueTypes("int")
                .pointerTypes("@Cast(\"gtsam::noiseModel::mEstimator::Base::ReweightScheme*\") Pointer")
                .cast()
                .cast());
        infoMap.put(new Info("gtsam::Verbosity").pointerTypes("Pointer").cast().skip());
        infoMap.put(new Info("Verbosity").pointerTypes("Pointer").cast().skip());
        infoMap.put(new Info("gtsam::IOFormat").pointerTypes("Pointer").cast().skip());
        infoMap.put(new Info("IOFormat").pointerTypes("Pointer").cast().skip());
        infoMap.put(new Info("constBlock").pointerTypes("Pointer").cast().skip());
        infoMap.put(new Info("ConstColXpr").pointerTypes("Pointer").cast().skip());
        infoMap.put(new Info("std::mt19937_64").pointerTypes("Pointer").cast().skip());
        infoMap.put(new Info("mt19937_64").pointerTypes("Pointer").cast().skip());
        infoMap.put(new Info("gtsam::Conditional").pointerTypes("Pointer").cast().skip());
        infoMap.put(new Info("Conditional").pointerTypes("Pointer").cast().skip());
        /* The concrete instantiation of the Conditional template that
           GaussianConditional derives from.  It is a real class in the
           native library, so it gets a Java class of its own. */
        infoMap.put(new Info("Conditional<gtsam::JacobianFactor,gtsam::GaussianConditional>")
                .pointerTypes("Pointer").cast().skip());
        infoMap.put(new Info("const_iterator").pointerTypes("Pointer").cast().skip());
        infoMap.put(new Info("iterator").pointerTypes("Pointer").cast().skip());

        /* ── The OptionalJacobian arguments of the Lie groups ────────
           The Lie groups take an optional Jacobian, which GTSAM
           declares through a nested typedef of their base class:

               template <class Class, int N>
               struct LieGroup {
                 typedef OptionalJacobian<N, N> ChartJacobian;

           The typedef lives in the base class, so the parser emits the
           bare name "ChartJacobian" and qualifies it with the
           namespace of the class that uses it:

               gtsam::ChartJacobian

           which does not exist -- the C++ compiler rejects the shim
           with

               error: no member named 'ChartJacobian' in namespace 'gtsam'

           The optional Jacobian is a fixed-size matrix of doubles, so
           it is carried as a pointer to its data, like the other Eigen
           types.  Each group has its own dimension, so the mapping has
           to be made for each of them, and the plain name is mapped
           onto the most common one (the 3x3 of the rotations) as a
           fallback.

           The "cppTypes" entry carries the concrete C++ type, which is
           what ends up in the "@Cast" annotation of the generated
           shim, so that the argument is passed as the type the
           native code actually expects. */
        String[][] chartJacobians = {
            { "gtsam::Pose2::ChartJacobian", "gtsam::OptionalJacobian<3, 3>" },
            { "gtsam::Pose3::ChartJacobian", "gtsam::OptionalJacobian<6, 6>" },
            { "gtsam::Rot2::ChartJacobian", "gtsam::OptionalJacobian<1, 1>" },
            { "gtsam::Rot3::ChartJacobian", "gtsam::OptionalJacobian<3, 3>" },
            { "gtsam::Cal3_S2::ChartJacobian", "gtsam::OptionalJacobian<5, 5>" },
            { "gtsam::Unit3::ChartJacobian", "gtsam::OptionalJacobian<2, 2>" },
            { "gtsam::EssentialMatrix::ChartJacobian", "gtsam::OptionalJacobian<5, 5>" },
            { "gtsam::Line3::ChartJacobian", "gtsam::OptionalJacobian<2, 2>" },
            { "gtsam::ChartJacobian", "gtsam::OptionalJacobian<3, 3>" },
        };
        for (String[] c : chartJacobians) {
            infoMap.put(new Info(c[0])
                    .cppTypes(c[1])
                    .pointerTypes("DoublePointer")
                    .cast());
        }

        /* GTSAM's concept-check macros.  They expand to a "using"
           declaration that only exists to make the compiler check that a
           type satisfies a concept; they carry no data and no runtime
           meaning.  The parser cannot expand them, so they are mapped to
           a type that carries nothing. */
        infoMap.put(new Info("GTSAM_CONCEPT_LIE_TYPE").pointerTypes("Pointer").cast().skip());
        infoMap.put(new Info("GTSAM_CONCEPT_TESTABLE_TYPE").pointerTypes("Pointer").cast().skip());
        infoMap.put(new Info("GTSAM_CONCEPT_MANIFOLD").pointerTypes("Pointer").cast().skip());
        infoMap.put(new Info("GTSAM_CONCEPT_METRIC_SPACE").pointerTypes("Pointer").cast().skip());

        /* The nested "Measurement" typedef of the camera classes.  It is
           Point2 for every camera GTSAM ships, and it is what the
           triangulation factor carries. */
        infoMap.put(new Info("gtsam::PinholeCamera::Measurement").pointerTypes("DoublePointer").cast().skip());
        infoMap.put(new Info("gtsam::CalibratedCamera::Measurement").pointerTypes("DoublePointer").cast().skip());
        infoMap.put(new Info("gtsam::PinholeCamera<gtsam::Pose3>::Measurement").pointerTypes("DoublePointer").cast().skip());
        infoMap.put(new Info("gtsam::CalibratedCamera<gtsam::Pose3>::Measurement").pointerTypes("DoublePointer").cast().skip());
        infoMap.put(new Info("gtsam::TriangulationFactor<gtsam::Point3>::Measurement").pointerTypes("DoublePointer").cast().skip());
        infoMap.put(new Info("Measurement").pointerTypes("DoublePointer").cast().skip());

        /* The nested "Translation" and "Rotation" typedefs of the pose
           classes.  They are the translation and the rotation part of a
           pose, which for Pose2 and Pose3 are Eigen vectors. */
        for (String pose : new String[] { "gtsam::Pose2", "gtsam::Pose3" }) {
            String shortName = pose.substring(pose.lastIndexOf(':') + 1);
            infoMap.put(new Info(pose + "::Translation").pointerTypes("DoublePointer").cast().skip());
            infoMap.put(new Info(pose + "::Rotation").pointerTypes("DoublePointer").cast().skip());
            infoMap.put(new Info("gtsam::PoseTranslationPrior<" + pose + ">::Translation")
                    .pointerTypes("DoublePointer").cast().skip());
            infoMap.put(new Info("gtsam::PoseRotationPrior<" + pose + ">::Rotation")
                    .pointerTypes("DoublePointer").cast().skip());
        }
        infoMap.put(new Info("Translation").pointerTypes("DoublePointer").cast().skip());
        infoMap.put(new Info("Rotation").pointerTypes("DoublePointer").cast().skip());

        /* The clone() and negate() methods of the linear factors return a
           shared pointer to the very class they are declared in.  Java
           requires an overriding method to return the same type or a
           subtype of it, so each of them needs to name its own class
           instead of the generic Pointer.

           The class itself must stay a *pointer* type: NonlinearFactor
           and GaussianFactor are abstract, and a value type would make
           the generated shim cast a pointer to a value, which does not
           compile for an abstract class. */
        for (String f : new String[] { "gtsam::GaussianFactor", "gtsam::JacobianFactor",
                                        "gtsam::GaussianConditional", "gtsam::NonlinearFactor" }) {
            String shortName = f.substring(f.lastIndexOf(':') + 1);
            infoMap.put(new Info(f + "::This")
                    .cppTypes(f)
                    .pointerTypes(shortName)
                    .cast());
            infoMap.put(new Info(f)
                    .cppTypes(f)
                    .pointerTypes(shortName)
                    .cast());
        }

        /* The convenience aliases of NoiseModelFactorN.  They are plain
           macros, so the parser sees them as identifiers that have to
           resolve to a type. */
        for (int n = 1; n <= 6; n++) {
            infoMap.put(new Info("gtsam::NoiseModelFactor" + n)
                    .pointerTypes("Pointer").cast().skip());
            infoMap.put(new Info("NoiseModelFactor" + n)
                    .pointerTypes("Pointer").cast().skip());
        }

        /* ── The helper functions ────────────────────────────────────
           The helper header declares the functions that stand in for
           the member function templates of GTSAM's own classes:

               gtsam::javacpp::addFactor(graph, factor);
               gtsam::javacpp::insertPose2(values, key, value);
               gtsam::javacpp::getPose2(values, key, value);

           The functions take their arguments by reference, so the
           generated shim dereferences the pointers it is handed.  The
           casts name the concrete C++ types, because the parser would
           otherwise resolve the names against the namespace of the
           helper header and come up with "void*".

           The last argument of "getPose2" is an output parameter: it
           is a plain pointer to the pose, and the function fills it
           in. */
        infoMap.put(new Info("gtsam::javacpp::addFactor")
                .cppTypes("gtsam::javacpp::addFactor")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("gtsam::javacpp::insertPose2")
                .cppTypes("gtsam::javacpp::insertPose2")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("gtsam::javacpp::insertPose3")
                .cppTypes("gtsam::javacpp::insertPose3")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("gtsam::javacpp::getPose2")
                .cppTypes("gtsam::javacpp::getPose2")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("gtsam::javacpp::getPose3")
                .cppTypes("gtsam::javacpp::getPose3")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("gtsam::javacpp::betweenJacobian2")
                .cppTypes("gtsam::javacpp::betweenJacobian2")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("gtsam::javacpp::betweenFactorJacobian2")
                .cppTypes("gtsam::javacpp::betweenFactorJacobian2")
                .pointerTypes("Pointer")
                .cast());

        /* The nested option types of the parameter classes ─────────
           ISAM2Params, NonlinearOptimizerParams and DoglegParams
           declare their options as nested types.  They are carried as
           opaque pointers. */
        String[][] options = {
            { "OptimizationParams", "Pointer" },
            { "RelinearizationThreshold", "Pointer" },
            /* The preintegration classes name their parameter struct
               through a nested typedef, "typedef PreintegrationParams
               Params;", and the typedef is declared inside the class,
               so the shim would have to say "Params" on its own.  The
               typedef is mapped onto the class it names, so that the
               generated code refers to the concrete type. */
            { "gtsam::PreintegrationBase::Params", "PreintegrationParams" },
            { "gtsam::PreintegratedRotation::Params", "PreintegratedRotationParams" },
            { "gtsam::ManifoldPreintegration::Params", "PreintegrationParams" },
            { "gtsam::TangentPreintegration::Params", "PreintegrationParams" },
            { "TrustRegionAdaptationMode", "Pointer" },
            { "Params", "Pointer" },
            { "ISAM2Result", "Pointer" },
            { "solution", "Pointer" },
            { "ordering", "Pointer" },
            { "factorization", "Pointer" },
            { "graph", "Pointer" },
            { "BayesTree", "Pointer" },
            { "Conditional", "Pointer" },
            { "Block", "Pointer" },
            { "ColXpr", "Pointer" },
        };
        for (String[] o : options) {
            infoMap.put(new Info(o[0])
                    .pointerTypes(o[1])
                    .cast()
                    .skip());
        }

        /* ── The inner types and the Boost iterators ─────────────────
           The nested types of GTSAM's classes (the iterators of
           Values, the blocks of VerticalBlockMatrix, ...) and the
           Boost iterator adaptors are never used from Java, but their
           names leak into the signatures of the methods that return
           them.  They are carried as opaque pointers. */
        String[][] nested = {
            { "iterator", "Pointer" },
            { "const_iterator", "Pointer" },
            { "reverse_iterator", "Pointer" },
            { "const_reverse_iterator", "Pointer" },
            { "value_type", "Pointer" },
            { "shared_ptr", "Pointer" },
            { "none_t", "Pointer" },
            { "boost::none", "Pointer" },
            { "boost::transform_iterator", "Pointer" },
            { "boost::iterator_range", "Pointer" },
            { "boost::iterator", "Pointer" },
            { "boost::assign::list_inserter", "Pointer" },
            { "boost::optional", "Pointer" },
            { "boost::posix_time::ptime", "LongPointer" },
            { "std::shared_ptr", "Pointer" },
            { "std::unique_ptr", "Pointer" },
            { "std::weak_ptr", "Pointer" },
            { "std::map", "Pointer" },
            { "std::set", "Pointer" },
            { "std::array", "Pointer" },
            { "std::tuple", "Pointer" },
            { "std::function", "Pointer" },
            { "std::optional", "Pointer" },
            { "std::variant", "Pointer" },
            { "std::mt19937", "Pointer" },
            { "std::mt19937_64", "Pointer" },
            { "std::ios_base", "Pointer" },
            { "std::type_info", "Pointer" },
            { "boost::tuple", "Pointer" },
            { "boost::serialization::access", "Pointer" },
            { "boost::variant", "Pointer" },
            { "boost::mp11::index_sequence", "Pointer" },
            { "constBlock", "Pointer" },
            { "VerticalBlockMatrix", "Pointer" },
            { "gtsam::CustomErrorFunction", "Pointer" },
            { "gtsam::ReweightScheme", "Pointer" },
            { "gtsam::SfmCamera", "Pointer" },
            { "gtsam::SfmMeasurement", "Pointer" },
            { "gtsam::SiftIndex", "Pointer" },
            { "gtsam::PinholeCamera", "Pointer" },
            { "gtsam::Conditional", "Pointer" },
            { "gtsam::EliminationTraits", "Pointer" },
            { "gtsam::GraphvizFormatting", "Pointer" },
            { "gtsam::Dampen", "Pointer" },
            { "gtsam::IOFormat", "Pointer" },
            { "gtsam::Verbosity", "Pointer" },
            { "gtsam::OrderingType", "Pointer" },
            { "gtsam::MatrixX2d", "Pointer" },
            { "gtsam::Point2Pairs", "Pointer" },
            { "gtsam::Point3Pairs", "Pointer" },
            { "gtsam::Testable<gtsam::GaussianConditional>", "Pointer" },
            { "gtsam::Values::deref_iterator", "Pointer" },
            { "gtsam::Values::iterator", "Pointer" },
            { "gtsam::Values::const_iterator", "Pointer" },
            { "gtsam::Values::value_type", "Pointer" },
            { "gtsam::Values::KeyValuePair", "Pointer" },
            { "gtsam::Values::ConstKeyValuePair", "Pointer" },
            { "gtsam::Values::KeyValuePtrPair", "Pointer" },
            { "gtsam::Values::ConstKeyValuePtrPair", "Pointer" },
            { "gtsam::Values::KeyValuePairAllocator", "Pointer" },
            { "gtsam::Values::KeyValuePtrPairAllocator", "Pointer" },
            { "gtsam::KeyValueMap", "Pointer" },
            { "gtsam::KeyMap", "Pointer" },
            { "gtsam::KeyVector", "Pointer" },
            { "gtsam::VariableSlots", "Pointer" },
            { "gtsam::VerticalBlockMatrix", "Pointer" },
            { "gtsam::SymmetricBlockMatrix", "Pointer" },
            { "gtsam::MatrixX2d", "Pointer" },
            { "gtsam::FactorGraph", "Pointer" },
        };
        for (String[] n : nested) {
            infoMap.put(new Info(n[0])
                    .pointerTypes(n[1])
                    .cast()
                    .skip());
        }

        /* ── The base classes of the templates ───────────────────────
           GTSAM's classes derive from templates: Pose2 from
           LieGroup<Pose2,3>, GaussianFactorGraph from
           FactorGraph<GaussianFactor,...>, Values from
           ValueMap<...>.  JavaCPP would emit a Java class for each of
           those base templates, but the templates are never
           instantiated on their own in the native library, so there
           are no symbols to link against.  Skipping them makes the
           derived class stand on its own.

           Only the *templates* and the abstract bases are listed here.
           The concrete classes (Values, Factor, NonlinearFactorGraph,
           ...) must stay, because those are the ones the Java API
           uses.

           The names have to match exactly what the parser looks up,
           which is the C++ name of the base class as it is spelled in
           the header -- the template arguments included. */
        String[][] bases = {
            { "gtsam::LieGroup<Pose2,3>", "Pointer" },
            { "gtsam::LieGroup<Pose3,6>", "Pointer" },
            { "gtsam::LieGroup<Rot2,1>", "Pointer" },
            { "gtsam::LieGroup<Rot3,3>", "Pointer" },
            { "gtsam::internal::LieGroup<Pose2>", "Pointer" },
            { "gtsam::internal::LieGroup<Pose3>", "Pointer" },
            { "gtsam::internal::LieGroup<Rot2>", "Pointer" },
            { "gtsam::internal::LieGroup<Rot3>", "Pointer" },
            { "gtsam::internal::Manifold<gtsam::Cal3_S2>", "Pointer" },
            { "gtsam::internal::Manifold<gtsam::EssentialMatrix>", "Pointer" },
            { "gtsam::internal::Manifold<gtsam::Line3>", "Pointer" },
            { "gtsam::internal::Manifold<gtsam::NavState>", "Pointer" },
            { "gtsam::internal::Manifold<gtsam::Unit3>", "Pointer" },
            { "gtsam::FactorGraph<gtsam::GaussianFactor>", "Pointer" },
            { "gtsam::FactorGraph<gtsam::JacobianFactor>", "Pointer" },
            { "gtsam::FactorGraph<CONDITIONAL>", "Pointer" },
            { "gtsam::ClusterTree<GRAPH>", "Pointer" },
            { "gtsam::EliminatableClusterTree<BAYESTREE,GRAPH>", "Pointer" },
            { "gtsam::EliminateableFactorGraph<gtsam::GaussianFactorGraph>", "Pointer" },
            { "BayesTree<ISAM2Clique>", "Pointer" },
            { "Conditional<gtsam::JacobianFactor,gtsam::GaussianConditional>", "Pointer" },
            { "gtsam::NoiseModelFactorN<VALUE>", "Pointer" },
            { "gtsam::NoiseModelFactorN<VALUE,VALUE>", "Pointer" },
            { "gtsam::NoiseModelFactorN<POSE>", "Pointer" },
            { "gtsam::NoiseModelFactorN<Rot3>", "Pointer" },
            { "gtsam::NoiseModelFactorN<POINT,TRANSFORM,POINT>", "Pointer" },
            { "gtsam::NoiseModelFactorN<gtsam::Point3>", "Pointer" },
            { "gtsam::NoiseModelFactorN<gtsam::Point3,gtsam::Point3>", "Pointer" },
            { "gtsam::ExpressionFactor<T>", "Pointer" },
            { "gtsam::ExpressionFactorN<T,A1,A2>", "Pointer" },
            { "gtsam::Testable<ISAM2>", "Pointer" },
            { "gtsam::Testable<NonlinearFactorGraph>", "Pointer" },
            { "gtsam::Testable<gtsam::GaussianConditional>", "Pointer" },
            { "gtsam::Testable<gtsam::GaussianFactor>", "Pointer" },
            { "gtsam::Testable<gtsam::GaussianFactorGraph>", "Pointer" },
            { "gtsam::Testable<gtsam::JacobianFactor>", "Pointer" },
            { "gtsam::Testable<gtsam::NonlinearFactor>", "Pointer" },
            { "gtsam::Testable<gtsam::PreintegratedRotation>", "Pointer" },
            { "gtsam::Testable<gtsam::SfmData>", "Pointer" },
            { "gtsam::Testable<gtsam::SfmTrack>", "Pointer" },
            { "gtsam::Testable<gtsam::Symbol>", "Pointer" },
            { "gtsam::Testable<gtsam::Values>", "Pointer" },
            { "gtsam::Testable<gtsam::VariableIndex>", "Pointer" },
            { "gtsam::Testable<gtsam::VectorValues>", "Pointer" },
            { "gtsam::Testable<gtsam::noiseModel::Constrained>", "Pointer" },
            { "gtsam::Testable<gtsam::noiseModel::Diagonal>", "Pointer" },
            { "gtsam::Testable<gtsam::noiseModel::Gaussian>", "Pointer" },
            { "gtsam::Testable<gtsam::noiseModel::Isotropic>", "Pointer" },
            { "gtsam::Testable<gtsam::noiseModel::Unit>", "Pointer" },
            { "gtsam::Testable<gtsam::BetweenFactor<gtsam::Pose2> >", "Pointer" },
            { "gtsam::Testable<gtsam::BetweenConstraint<VALUE> >", "Pointer" },
            { "gtsam::Testable<gtsam::ExpressionFactor<T> >", "Pointer" },
            { "gtsam::Testable<gtsam::ExpressionFactorN<T> >", "Pointer" },
            { "gtsam::Testable<gtsam::PriorFactor<gtsam::Pose2> >", "Pointer" },
            { "gtsam::Testable<gtsam::ReferenceFrameFactor<gtsam::Pose3> >", "Pointer" },
            { "HasBearing<Pose2,T,Rot2>", "Pointer" },
            { "HasBearing<Pose3,Pose3,gtsam::Unit3>", "Pointer" },
            { "HasBearing<Pose3,gtsam::Point3,gtsam::Unit3>", "Pointer" },
            { "HasRange<Pose2,T,double>", "Pointer" },
            { "HasRange<Pose3,T,double>", "Pointer" },
            { "std::function<bool(V*,V*)>", "Pointer" },
            { "std::function<bool(const V&,const V&)>", "Pointer" },
            { "std::list<VALUE,internal::FastDefaultAllocator<VALUE>::type>", "Pointer" },
            { "std::set<VALUE,std::less<VALUE>,internal::FastDefaultAllocator<VALUE>::type>", "Pointer" },
            { "std::map<KEY,VALUE,std::less<KEY>,internal::FastDefaultAllocator<std::pair<const KEY,VALUE> >::type>", "Pointer" },
            { "gtsam::BayesTree", "Pointer" },
            { "gtsam::ClusterTree", "Pointer" },
            { "gtsam::EliminateableFactorGraph", "Pointer" },
            { "gtsam::EliminatableClusterTree", "Pointer" },
            { "gtsam::Value", "Pointer" },
            { "gtsam::Manifold", "Pointer" },
            { "gtsam::Group", "Pointer" },
            { "gtsam::Base", "Pointer" },
            { "gtsam::Rot3::SO3", "Pointer" },
            { "gtsam::Expression", "Pointer" },
            { "gtsam::ExpressionFactor2", "Pointer" },
            { "gtsam::ExpressionFactorN", "Pointer" },
            { "gtsam::Bearing", "Pointer" },
            { "gtsam::BetweenConstraint", "Pointer" },
            { "gtsam::CRefCallAddCopy", "Pointer" },
            { "gtsam::CRefCallPushBack", "Pointer" },
            { "gtsam::RefCallPushBack", "Pointer" },
            { "gtsam::EliminationTraits", "Pointer" },
            { "gtsam::GraphvizFormatting", "Pointer" },
            { "gtsam::Dampen", "Pointer" },
            { "gtsam::SO3", "Pointer" },
            { "gtsam::IterationHook", "Pointer" },
            { "gtsam::IterativeOptimizationParameters", "Pointer" },
            { "gtsam::OrderingType", "Pointer" },
            { "gtsam::IOFormat", "Pointer" },
            { "gtsam::Verbosity", "Pointer" },
            { "gtsam::Point2Pairs", "Pointer" },
            { "gtsam::Point3Pairs", "Pointer" },
            { "gtsam::SfmMeasurement", "Pointer" },
            { "gtsam::SiftIndex", "Pointer" },
            { "gtsam::PinholeCamera", "Pointer" },
            { "gtsam::MatrixX2d", "Pointer" },
            { "gtsam::Filtered", "Pointer" },
            { "gtsam::KeyValueMap", "Pointer" },
            { "gtsam::BayesTreeOrphanWrapper", "Pointer" },
            { "gtsam::EliminationTree::Node", "Pointer" },
            { "gtsam::ClusterTree::Cluster", "Pointer" },
            { "gtsam::VerticalBlockMatrix", "Pointer" },
            { "gtsam::CustomErrorFunction", "Pointer" },
            { "gtsam::SfmCamera", "Pointer" },
            { "gtsam::Conditional", "Pointer" },
            { "gtsam::FactorGraph", "Pointer" },
            { "gtsam::NoiseModelFactor", "Pointer" },
            { "gtsam::NoiseModelFactorN", "Pointer" },
            /* The abstract classes.  Their constructors are public in
               the headers, but the classes have pure virtual methods,
               so the C++ compiler rejects an allocation of one:

                   error: allocating an object of abstract class type
                          'gtsam::CustomFactor'

               The concrete subclasses are what the Java code uses, so
               the abstract bases are skipped: the parser then emits no
               constructor for them at all.

               Only the *concrete* classes are listed here.  The
               templated factors -- BetweenFactor, PriorFactor and
               their kin -- are not abstract; the parser instantiates
               them with the variable type, and skipping them would
               leave the instantiation without a base class:

                   error: allocating an object of abstract class type
                          'gtsam::BetweenFactor<gtsam::Pose2>'
               */
            { "gtsam::CustomFactor", "Pointer" },
            { "gtsam::RotateFactor", "Pointer" },
            { "gtsam::TranslationFactor", "Pointer" },
            { "gtsam::FrobeniusFactor", "Pointer" },
            { "gtsam::Rot3Vector", "Pointer" },
            { "gtsam::ExpressionFactor", "Pointer" },
        };
        for (String[] b : bases) {
            infoMap.put(new Info(b[0])
                    .pointerTypes(b[1])
                    .cast()
                    .skip());
        }

        /* ── The classes whose base list contains a skipped template ──
           When a class derives from a template that is in the list
           above, the Parser marks the whole class as skipped and emits
           nothing for it -- not even a stub.  On a platform where
           GTSAM_EXPORT expands to a visibility attribute the base list
           is not resolved at all, so the problem does not show up
           there; on Linux, where the macro expands to nothing, it does.

           Giving the class its own Info with an explicit base keeps it:
           the Parser only applies the "skip the derived class" rule
           when the class has no base set, and it then uses the base
           named here instead of the skipped template.

           All of these are leaf types of the geometry API, and the base
           they are given is Pointer, which is what the skipped mixins
           would have contributed anyway. */
        String[] derivedFromSkipped = {
            "gtsam::Pose3", "gtsam::Rot3", "gtsam::Rot2", "gtsam::Pose2",
            "gtsam::Cal3_S2", "gtsam::Unit3", "gtsam::Line3",
            "gtsam::EssentialMatrix", "gtsam::NavState",
            "gtsam::NonlinearFactorGraph",
        };
        for (String d : derivedFromSkipped) {
            infoMap.put(new Info(d).base("Pointer"));
        }

        /* GTSAM's KeyFormatter is a std::function taking a Key and
           returning a string.  The parser would turn it into a
           by-value std::function, which cannot be passed by value
           across the JNI boundary, so it is carried as an opaque
           pointer.

           The cast matters: the parameter is passed by reference, so
           the shim dereferences the pointer to get a
           "const gtsam::KeyFormatter&".  Without the cast the pointer
           is a plain "void*", and dereferencing it does not compile.

           The cast is given as an "annotations" entry rather than as
           part of the pointer type, because the parser adds a cast of
           its own whenever the C++ name of the type differs from the
           Java one -- and the two casts would then both end up on the
           parameter, which is not a legal Java annotation. */
        infoMap.put(new Info("gtsam::KeyFormatter")
                .cppTypes("gtsam::KeyFormatter")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"const gtsam::KeyFormatter*\")"));
        infoMap.put(new Info("std::function<std::string(gtsam::Key)>")
                .cppTypes("gtsam::KeyFormatter")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"const gtsam::KeyFormatter*\")"));
        infoMap.put(new Info("std::function<std::string(unsigned long)>")
                .cppTypes("gtsam::KeyFormatter")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"const gtsam::KeyFormatter*\")"));

        /* The KeyInfo of the iterative solvers is a class that derives
           from a std::map, and the parser resolves its base class
           against the KeyFormatter, which is a std::function of the
           same shape.  The generated call then reads

               ptr->optimize(*(const gtsam::KeyFormatter*)ptr0)

           and the C++ compiler rejects it with

               error: no matching member function for call to 'optimize'

           The type is named as the class it is. */
        infoMap.put(new Info("gtsam::KeyInfo")
                .cppTypes("gtsam::KeyInfo")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"const gtsam::KeyInfo*\")"));
        infoMap.put(new Info("std::map<gtsam::Key, gtsam::KeyInfoEntry>")
                .cppTypes("gtsam::KeyInfo")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"const gtsam::KeyInfo*\")"));

        /* ── The map of the keys ─────────────────────────────────────
           The rekey method of the factors takes a map of the old keys
           to the new keys:

               virtual shared_ptr rekey(const std::map<Key,Key>& rekey_mapping) const;

           The parser resolves the map against the KeyFormatter, which
           is a std::function of the same shape, and the generated call
           then reads

               ptr->rekey((const gtsam::KeyInfo*)ptr0)

           and the C++ compiler rejects it with

               error: no matching member function for call to 'rekey'

           The map is named as the map of the keys it is. */
        String[][] keyMaps = {
            { "std::map<gtsam::Key, gtsam::Key>", "std::map<gtsam::Key, gtsam::Key>" },
            { "std::map<Key, Key>", "std::map<gtsam::Key, gtsam::Key>" },
            { "std::map<unsigned long long, unsigned long long>", "std::map<gtsam::Key, gtsam::Key>" },
            { "std::map<gtsam::Key,gtsam::Key>", "std::map<gtsam::Key, gtsam::Key>" },
        };
        for (String[] m : keyMaps) {
            infoMap.put(new Info(m[0])
                    .cppTypes(m[1])
                    .pointerTypes("Pointer")
                    .annotations("@Cast(\"const std::map<gtsam::Key, gtsam::Key>*\") @ByRef"));
        }

        /* ── The map of the constrained keys ────────────────────────
           The ordering of a factor graph takes a map of the keys to
           the number of the constraints:

               Ordering orderingCOLAMDConstrained(
                   const FastMap<Key, int>& constraints) const;

           The parser resolves the map against the KeyInfo, which is
           a class that derives from a std::map, and the generated
           call then reads

               ptr->orderingCOLAMDConstrained((const gtsam::KeyInfo*)ptr0)

           and the C++ compiler rejects it with

               error: reference to type 'const FastMap<Key, int>' could
                      not bind to an rvalue of type 'const gtsam::KeyInfo *'

           The map is named as the map it is. */
        String[][] fastMaps = {
            { "gtsam::FastMap<Key, int>", "gtsam::FastMap<Key, int>" },
            { "gtsam::FastMap<Key,int>", "gtsam::FastMap<Key, int>" },
            { "gtsam::FastMap<gtsam::Key, int>", "gtsam::FastMap<Key, int>" },
            /* The parser rebuilds the name of a template from the
               tokens of the header, and it drops the space that
               follows the comma.  The name that it looks up is
               therefore the one without the space, and the entry has
               to be made for that spelling as well. */
            { "gtsam::FastMap<gtsam::Key,int>", "gtsam::FastMap<Key, int>" },
            { "FastMap<gtsam::Key,int>", "gtsam::FastMap<Key, int>" },
            { "FastMap<gtsam::Key, int>", "gtsam::FastMap<Key, int>" },
            { "FastMap<Key, int>", "gtsam::FastMap<Key, int>" },
            { "FastMap<Key,int>", "gtsam::FastMap<Key, int>" },
        };
        for (String[] m : fastMaps) {
            infoMap.put(new Info(m[0])
                    .cppTypes(m[1])
                    .pointerTypes("Pointer")
                    .annotations("@Cast(\"const gtsam::FastMap<gtsam::Key, int>*\") @ByRef"));
        }

        /* ── Symbol::ChrTest ─────────────────────────────────────────
           The method returns a filter function:

               static std::function<bool(Key)> ChrTest(unsigned char c);

           A std::function cannot be returned by value across the JNI
           boundary, so the parser emits it as a boolean, which the C++
           compiler rejects with

               error: cannot cast from type 'std::function<bool (Key)>'
                      to pointer type 'const gtsam::KeyFormatter *'

           The method is a convenience for the C++ users of Values::
           filter, and the filter function is not usable from Java
           either way, so it is dropped from the header. */
        infoMap.put(new Info("gtsam::Symbol::ChrTest").skip());

        /* ── RotateDirectionsFactor ──────────────────────────────────
           The factor has a single constructor, which takes four
           arguments:

               RotateDirectionsFactor(Key key, const Unit3& i_p,
                   const Unit3& c_z, const SharedNoiseModel& model);

           There is no default constructor, but JavaCPP emits one
           anyway, because it does not know about the constructors of
           the base classes.  The generated shim then reads

               new gtsam::RotateDirectionsFactor()
               new gtsam::RotateDirectionsFactor[arg0]

           and the C++ compiler rejects both with

               error: no matching constructor for initialization of
                      'gtsam::RotateDirectionsFactor'

           The factor is not needed by the pose graph benchmarks, so it
           is dropped from the header. */
        infoMap.put(new Info("gtsam::RotateDirectionsFactor").skip());

        /* ── The comparison operators of Symbol ──────────────────────
           Symbol has both a comparison against another Symbol and one
           against a Key:

               bool operator==(const Symbol& comp) const;
               bool operator==(Key comp) const;

           The parser picks the Key overload for the Java method that
           takes a long, and the generated shim compares a Symbol with
           a jlong, which is ambiguous:

               error: use of overloaded operator '==' is ambiguous
                      (with operand types 'gtsam::Symbol' and 'jlong')

           The comparison against a Key is the one that the Java code
           uses, so the Symbol overload is dropped from the header. */
        infoMap.put(new Info("gtsam::Symbol::operator==").skip());
        infoMap.put(new Info("gtsam::Symbol::operator!=").skip());

        /* ── The generic assert_equal ────────────────────────────────
           Testable.h declares a template:

               template<class V>
               bool assert_equal(const V& expected, const V& actual, double tol = 1e-9)

           The parser cannot resolve the template argument, so it
           instantiates the template with "void" and the shim calls it
           with a void pointer:

               error: no matching function for call to 'assert_equal'

           The template is only a convenience for the C++ users of the
           library, and the concrete overloads that the parser does
           resolve (the ones for the Eigen types) are kept, so the
           template itself is dropped from the header. */
        infoMap.put(new Info("gtsam::assert_equal").skip());

        /* The iteration hook of the nonlinear optimizers is a
           std::function<void(size_t, double, double)>.  Without an
           entry of its own the parser takes it for a plain function
           pointer, and the generated Java reads

               void(size_t,double,double) iterationHook()

           which is not valid Java.  Carrying it as an opaque pointer
           keeps the member accessible. */
        infoMap.put(new Info("std::function<void(size_t,double,double)>")
                .cppTypes("gtsam::NonlinearOptimizerParams::IterationHook")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"const gtsam::NonlinearOptimizerParams::IterationHook*\")"));
        infoMap.put(new Info("gtsam::NonlinearOptimizerParams::IterationHook")
                .cppTypes("gtsam::NonlinearOptimizerParams::IterationHook")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"const gtsam::NonlinearOptimizerParams::IterationHook*\")"));

        /* ── The std::function parameters of the factor graphs ───────
           The factor graphs take an elimination function and a damping
           function, both of which are std::function typedefs of the
           base class:

               typedef std::function<EliminationResult(
                   const FactorGraphType&, const Ordering&)> Eliminate;
               typedef std::function<void(
                   const boost::shared_ptr<HessianFactor>&)> Dampen;

           The typedefs live in the base class, so the parser emits the
           bare names, which do not name any type in the generated
           shim.  Carried as a plain "Pointer", the shim dereferences
           the pointer as a "void", and the C++ compiler rejects the
           result with

               error: ISO C++ does not allow indirection on operand of type 'const void *'
               error: right operand to ? is void, but left operand is of type 'std::function<...>'

           The cast below names the type the pointer really points at,
           so that the dereference yields the std::function that the
           native code expects.  The default value of the argument is
           spelled in C++ too, and it is the one of the std::function
           itself. */
        String[][] stdFunctions = {
            { "gtsam::Eliminate",
              "std::function<gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph&, const gtsam::Ordering&)>" },
            { "Eliminate",
              "std::function<gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph&, const gtsam::Ordering&)>" },
            { "gtsam::Dampen",
              "std::function<void(const boost::shared_ptr<gtsam::HessianFactor>&)>" },
            { "Dampen",
              "std::function<void(const boost::shared_ptr<gtsam::HessianFactor>&)>" },
        };
        for (String[] f : stdFunctions) {
            infoMap.put(new Info(f[0])
                    .cppTypes(f[1])
                    .pointerTypes("Pointer")
                    .annotations("@Cast(\"const " + f[1] + "*\")"));
        }

        /* ── The bare signatures of the callback parameters ─────────
           The parser rebuilds the name of a callback parameter from
           the tokens of the header, and in doing so it drops the
           space that follows the comma.  The parameter of

               VectorValues optimize(
                   const Eliminate& function = ...) const;

           therefore comes out as

               std::function<
                   gtsam::GaussianFactorGraph::EliminationResult(
                       const gtsam::GaussianFactorGraph&,
                       const gtsam::Ordering&)>

           with the comma of the argument list *not* followed by a
           space.  The entry above, which spells the type with the
           space, is therefore never found, and the lookup falls
           through to the partial match, which lands on the entry of
           the "KeyFormatter" (a std::function of a string).  The
           generated shim then passes the callback as a formatter,
           and the C++ compiler rejects it with

               error: no matching member function for call to 'optimize'
                      no known conversion from 'const gtsam::KeyFormatter *'
                      to 'const Eliminate'

           The entries below repeat the types without the space, so
           that the exact lookup succeeds.

           The elimination callback is taken by const reference, so
           its pointer has to be dereferenced by the shim, which is
           what the "@ByRef" annotation asks for.  Without it, the
           shim passes the pointer itself, and the C++ compiler
           rejects it with

               error: no matching member function for call to 'optimize'
                      no known conversion from
                          'const std::function<...> *'
                      to 'const Eliminate &'

           The damping and the filter callbacks are taken by value,
           and they keep the plain cast. */
        String[][] tightCallbacks = {
            { "std::function<gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph&,const gtsam::Ordering&)>",
              "std::function<gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph&,const gtsam::Ordering&)>",
              "@ByRef" },
            { "std::function<void(const boost::shared_ptr<gtsam::HessianFactor>&)>",
              "std::function<void(const boost::shared_ptr<gtsam::HessianFactor>&)>",
              "" },
            { "std::function<bool(gtsam::Key)>",
              "std::function<bool(gtsam::Key)>",
              "" },
        };
        for (String[] t : tightCallbacks) {
            infoMap.put(new Info(t[0])
                    .cppTypes(t[1])
                    .pointerTypes("Pointer")
                    .annotations("@Cast(\"const " + t[1] + "*\")" + (t[2].length() > 0 ? " " + t[2] : "")));
        }

        /* ── The default value of the elimination callback ───────────
           The parameter of

               VectorValues optimize(
                   const Eliminate& function
                       = EliminationTraitsType::DefaultEliminate) const;

           has a default value, and JavaCPP turns it into the
           "nullValue" of the parameter.  It builds the value from the
           name of the type of the parameter, which is the *unwrapped*
           signature of the callback:

               gtsam::GaussianFactorGraph::EliminationResult(
                   const gtsam::GaussianFactorGraph&,
                   const gtsam::Ordering&)
                   (gtsam::GaussianFactorGraph::EliminationTraitsType
                        ::DefaultEliminate)

           That is not a valid expression: the name of the type is a
           function type, and it cannot be constructed from the
           default elimination function, which has a different
           signature.  The C++ compiler rejects it with

               error: expected expression

           The default value is therefore dropped from the header.
           The method keeps working, and the Java code can call the
           overload without the callback -- which is what the pose
           graph benchmarks do. */
        String eliminateResult =
            "gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph&,const gtsam::Ordering&)";
        String defaultEliminate =
            "gtsam::GaussianFactorGraph::EliminationTraitsType::DefaultEliminate";
        String[][] callbackDefaults = {
            { eliminateResult + "(" + defaultEliminate + ")" },
            { "gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph&, const gtsam::Ordering&)"
                + "(" + defaultEliminate + ")" },
        };
        for (String[] c : callbackDefaults) {
            infoMap.put(new Info(c[0]).skip());
        }

        /* ── The std::function and the map parameters ───────────────
           A few methods take a std::function or a std::map by
           reference:

               Ordering orderingCOLAMDConstrained(const FastMap<Key, int>& constraints) const;
               NonlinearFactorGraph rekey(const std::map<Key,Key>& rekey_mapping) const;
               bool equals(const Base& expected, ...) const;

           The parser resolves those to the bare "std::map" and
           "std::function" names, which the "nested" list above
           carries as an opaque "Pointer".  The shim then
           dereferences the pointer as a "void", which the C++
           compiler rejects with

               error: ISO C++ does not allow indirection on operand of type 'const void *'
               error: reference to type 'const std::map<Key, Key>' could not bind to an lvalue of type 'const void'

           The entries below name the type the pointer really points
           at, so that the dereference yields the container the native
           code expects. */
        String[][] containers = {
            { "gtsam::FastMap<Key, int>",
              "gtsam::FastMap<Key, int>",
              "const gtsam::FastMap<Key, int>*" },
            { "gtsam::FastMap<Key, int> const",
              "gtsam::FastMap<Key, int>",
              "const gtsam::FastMap<Key, int>*" },
            // "Key" is a typedef of "gtsam::Key", which is itself a
            // typedef of "unsigned long long".  The generated code
            // refers to the bare name "Key", which does not resolve
            // outside of the namespace, so the casts below spell the
            // type out in full.
            { "std::map<Key, Key>",
              "std::map<gtsam::Key, gtsam::Key>",
              "const std::map<gtsam::Key, gtsam::Key>*" },
            { "std::map<Key,Key>",
              "std::map<gtsam::Key, gtsam::Key>",
              "const std::map<gtsam::Key, gtsam::Key>*" },
            { "std::map<unsigned long long, unsigned long long>",
              "std::map<gtsam::Key, gtsam::Key>",
              "const std::map<gtsam::Key, gtsam::Key>*" },
            { "std::function<bool(gtsam::Key)>",
              "std::function<bool(gtsam::Key)>",
              "const std::function<bool(gtsam::Key)>*" },
            { "std::function<bool(unsigned long long)>",
              "std::function<bool(gtsam::Key)>",
              "const std::function<bool(gtsam::Key)>*" },
            /* The elimination callback of the Gaussian factor graph. The
               parser resolves it as a std::function of a pair of shared
               pointers, and the shim would dereference the argument as a
               void pointer without a cast. The callback is named as the
               one of the traits, so that the cast below applies. */
            { "std::function<gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph&, const gtsam::Ordering&)>",
              "std::function<gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph&, const gtsam::Ordering&)>",
              "const std::function<gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph&, const gtsam::Ordering&)>*" },
            { "std::function<gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph &, const gtsam::Ordering &)>",
              "std::function<gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph&, const gtsam::Ordering&)>",
              "const std::function<gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph&, const gtsam::Ordering&)>*" },
            /* The same, for the Hessian factor graph. */
            { "std::function<void(const boost::shared_ptr<gtsam::HessianFactor>&)>",
              "std::function<void(const boost::shared_ptr<gtsam::HessianFactor>&)>",
              "const std::function<void(const boost::shared_ptr<gtsam::HessianFactor>&)>*" },
            { "std::function<void(const boost::shared_ptr<gtsam::HessianFactor> &)>",
              "std::function<void(const boost::shared_ptr<gtsam::HessianFactor>&)>",
              "const std::function<void(const boost::shared_ptr<gtsam::HessianFactor>&)>*" },
        };
        for (String[] c : containers) {
            infoMap.put(new Info(c[0])
                    .cppTypes(c[1])
                    .pointerTypes("Pointer")
                    .annotations("@Cast(\"" + c[2] + "\")"));
        }

        /* ── The nested classes that share a name with an outer one ──
           GTSAM has three classes called "Base":

               gtsam::noiseModel::Base             (noise models)
               gtsam::noiseModel::mEstimator::Base  (robust loss models)

           The robust loss models (Cauchy, Huber, Tukey, ...) derive
           from the second one, but their "equals" method takes a
           "const Base&", and the parser resolves that unqualified name
           against the *outer* namespace first, so it comes out as
           gtsam::noiseModel::Base.  The generated call then tries to
           convert a noiseModel::Base into an mEstimator::Base, which
           no conversion exists for.

           The nested class therefore gets a peer class of its own, with
           a name of its own, so that the two are not confused.  It has
           to stay a *pointer* type: the parameter is passed by
           reference, and a value type would make the generated shim
           cast the pointer to a value, which fails for an abstract
           class. */
        infoMap.put(new Info("gtsam::noiseModel::mEstimator::Base")
                .cppTypes("gtsam::noiseModel::mEstimator::Base")
                .pointerTypes("MEstimatorBase")
                .cast());
        infoMap.put(new Info("gtsam::noiseModel::mEstimator::Base::This")
                .cppTypes("gtsam::noiseModel::mEstimator::Base")
                .pointerTypes("MEstimatorBase")
                .cast());
        infoMap.put(new Info("gtsam::noiseModel::Base")
                .cppTypes("gtsam::noiseModel::Base")
                .pointerTypes("Base")
                .cast());

        /* ── The "Shared*" aliases of the noise models ───────────────
           GTSAM declares a set of aliases right outside the
           noiseModel namespace:

               typedef noiseModel::Base::shared_ptr SharedNoiseModel;
               typedef noiseModel::Gaussian::shared_ptr SharedGaussian;
               ...

           The factors take a SharedNoiseModel, which is a handle to a
           noise model.  The parser leaves the alias name as it is, and
           no peer class of that name exists, so the Java compiler
           cannot find the symbol.  Each alias is mapped onto the
           handle it stands for, and given a peer class of its own so
           that the factors can be constructed with it. */
        String[][] sharedAliases = {
            { "gtsam::SharedNoiseModel", "gtsam::noiseModel::Base", "Base" },
            { "gtsam::SharedGaussian", "gtsam::noiseModel::Gaussian", "Gaussian" },
            { "gtsam::SharedDiagonal", "gtsam::noiseModel::Diagonal", "Diagonal" },
            { "gtsam::SharedConstrained", "gtsam::noiseModel::Constrained", "Constrained" },
            { "gtsam::SharedIsotropic", "gtsam::noiseModel::Isotropic", "Isotropic" },
        };
        for (String[] s : sharedAliases) {
            String handle = "boost::shared_ptr<" + s[1] + ">";
            /* The alias names a *handle*, and the factors take it by
               const reference.  The Java type is the class of the
               pointee, and the "@SharedPtr" annotation makes the shim
               hand the shared pointer over as an adapter, instead of
               copying the pointee -- which is what the const
               reference to the handle wants.

               Without the annotation, the shim dereferences the
               pointer as the pointee:

                   *(const gtsam::noiseModel::Base*)ptr3

               and the C++ compiler rejects the result with

                   error: incompatible operand types
                          ('boost::shared_ptr<gtsam::noiseModel::Base>' and
                           'const gtsam::noiseModel::Base') */
            infoMap.put(new Info(s[0])
                    .cppTypes(handle)
                    .pointerTypes(s[2])
                    .annotations("@SharedPtr"));
            infoMap.put(new Info(s[0] + "::shared_ptr")
                    .cppTypes(handle)
                    .pointerTypes(s[2])
                    .annotations("@SharedPtr"));
        }

        /* ── The Eigen expression types of JacobianFactor ───────────
           JacobianFactor names the Eigen expressions it hands out
           through nested typedefs:

               typedef VerticalBlockMatrix::constBlock constABlock;
               typedef constABlock::ConstColXpr constBVector;

           The typedefs are members of the class, so the parser emits
           the bare names, which do not name any type in the generated
           shim.  Each of them is mapped onto the Eigen type it
           stands for.

           The typedefs live in JacobianFactor, but the methods that
           use them are declared in the classes derived from it, so the
           bare names have to be mapped for each of them.  The parser
           would otherwise pick the most derived class that has such a
           member, and name the type "gtsam::GaussianDensity::constABlock",
           which does not exist. */
        String[][] eigenExprs = {
            { "constABlock", "Eigen::Block<const gtsam::Matrix>" },
            { "BVector", "Eigen::Block<gtsam::Matrix>::ColXpr" },
            { "constBVector", "Eigen::Block<const gtsam::Matrix>::ConstColXpr" },
        };
        for (String[] e : eigenExprs) {
            for (String scope : new String[] { "gtsam::JacobianFactor", "gtsam::GaussianFactor",
                                               "gtsam::GaussianConditional", "gtsam::GaussianDensity" }) {
                infoMap.put(new Info(scope + "::" + e[0])
                        .cppTypes(e[1])
                        .pointerTypes("Pointer")
                        .annotations("@Cast(\"" + e[1] + "*\")"));
            }
        }

        /* ── The nested iterator typedefs ───────────────────────────
           Several classes name their iterators through nested
           typedefs:

               typedef KeyVector::const_iterator const_iterator;

           The typedefs are members of the class, so the parser emits
           the bare name "const_iterator", which does not denote any
           type in the generated shim.  Each of them is mapped onto the
           iterator it stands for. */
        String[][] iterators = {
            { "gtsam::Factor", "gtsam::KeyVector::const_iterator" },
            { "gtsam::GaussianFactor", "gtsam::KeyVector::const_iterator" },
            { "gtsam::GaussianConditional", "gtsam::KeyVector::const_iterator" },
            { "gtsam::JacobianFactor", "gtsam::KeyVector::const_iterator" },
            { "gtsam::GaussianDensity", "gtsam::KeyVector::const_iterator" },
            { "gtsam::SymbolicConditional", "gtsam::KeyVector::const_iterator" },
        };
        for (String[] i : iterators) {
            infoMap.put(new Info(i[0] + "::const_iterator")
                    .cppTypes(i[1])
                    .pointerTypes("Pointer")
                    .annotations("@Cast(\"" + i[1] + "*\")"));
            infoMap.put(new Info(i[0] + "::iterator")
                    .cppTypes(i[1].replace("const_iterator", "iterator"))
                    .pointerTypes("Pointer")
                    .annotations("@Cast(\"" + i[1].replace("const_iterator", "iterator") + "*\")"));
        }
        /* The KeyMap of VariableIndex is a nested typedef, so its
           iterators are named "gtsam::VariableIndex::KeyMap::...".  The
           parser resolves the bare "KeyMap" against the namespace, which
           does not hold one:

               error: no member named 'KeyMap' in namespace 'gtsam';
                      did you mean 'gtsam::VariableIndex::KeyMap'?

           The map itself is a std::map, so the iterators are named as
           the iterators of a std::map. */
        infoMap.put(new Info("gtsam::VariableIndex::const_iterator")
                .cppTypes("std::map<gtsam::Key, gtsam::FactorIndices>::const_iterator")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"std::map<gtsam::Key, gtsam::FactorIndices>::const_iterator*\")"));
        infoMap.put(new Info("gtsam::VariableIndex::iterator")
                .cppTypes("std::map<gtsam::Key, gtsam::FactorIndices>::iterator")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"std::map<gtsam::Key, gtsam::FactorIndices>::iterator*\")"));
        infoMap.put(new Info("gtsam::KeyMap::const_iterator")
                .cppTypes("std::map<gtsam::Key, gtsam::FactorIndices>::const_iterator")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"std::map<gtsam::Key, gtsam::FactorIndices>::const_iterator*\")"));
        infoMap.put(new Info("gtsam::KeyMap::iterator")
                .cppTypes("std::map<gtsam::Key, gtsam::FactorIndices>::iterator")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"std::map<gtsam::Key, gtsam::FactorIndices>::iterator*\")"));

        /* ── The KeyMap of VariableIndex ──────────────────────────────
           VariableIndex keeps its index in a map:

               typedef FastMap<Key, FactorIndices> KeyMap;

           The typedef is a member of the class, so the parser emits
           the bare name "KeyMap", which does not denote any type in
           the generated shim:

               error: no member named 'KeyMap' in namespace 'gtsam'

           The map itself is a std::map, so it is named as one. */
        infoMap.put(new Info("gtsam::KeyMap")
                .cppTypes("std::map<gtsam::Key, gtsam::FactorIndices>")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"std::map<gtsam::Key, gtsam::FactorIndices>*\")"));
        infoMap.put(new Info("KeyMap")
                .cppTypes("std::map<gtsam::Key, gtsam::FactorIndices>")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"std::map<gtsam::Key, gtsam::FactorIndices>*\")"));

        /* ── The iterator of VectorValues ────────────────────────────
           VectorValues borrows its iterators from a map of its own:

               typedef ConcurrentMap<Key, Vector> Values;
               typedef Values::iterator iterator;
               typedef Values::const_iterator const_iterator;

           The typedefs are members of the class, so the parser emits
           the bare name "iterator", which does not denote any type in
           the generated shim:

               error: unknown type name 'iterator'

           The map of the VectorValues is a ConcurrentMap, which is a
           FastMap, which is a std::map with a pool allocator.  Its
           iterator is therefore the iterator of a std::map, and the
           methods that hand one out -- begin(), end(), find() --
           return exactly that.

           The iterator cannot be mapped onto the iterator of Values
           (the "boost::transform_iterator" that the old, deprecated
           API used), because the two are unrelated types, and the
           shim allocates the return value by value:

               error: no matching constructor for initialization of
                      'gtsam::Values::iterator'
         */
        /* The iterator of VectorValues is the iterator of the map that
           holds its vectors, so it is the iterator of a std::map.  The
           cast is spelled out as an annotation, rather than requested
           with "cast()", because the parser adds a cast of its own
           whenever the C++ name of the type differs from the Java one
           -- and the two casts would then both end up on the method,
           which is not a legal Java annotation ("@Cast is not a
           repeatable annotation interface"). */
        String vectorValuesIterator =
            "std::map<gtsam::Key, gtsam::Vector>::iterator";
        infoMap.put(new Info("gtsam::VectorValues::iterator")
                .cppTypes(vectorValuesIterator)
                .pointerTypes("Pointer")
                .annotations("@Cast(\"" + vectorValuesIterator + "*\")"));
        infoMap.put(new Info("gtsam::VectorValues::const_iterator")
                .cppTypes("std::map<gtsam::Key, gtsam::Vector>::const_iterator")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"std::map<gtsam::Key, gtsam::Vector>::const_iterator*\")"));

        /* ── The optional parameters of ISAM2::update ───────────────
           The method takes three optional references:

               const boost::optional<FastMap<Key, int> >&  constrainedKeys;
               const boost::optional<FastList<Key> >&      noRelinKeys;
               const boost::optional<FastList<Key> >&      extraReelimKeys;

           The value of the optional has to be named for the shim to
           be able to build one, and the FastMap and FastList of GTSAM
           are carried as opaque pointers. */
        String[][] optionals = {
            { "boost::optional<gtsam::FastMap<Key,int> >&",
              "boost::optional<gtsam::FastMap<Key, int> >" },
            { "boost::optional<gtsam::FastList<Key> >&",
              "boost::optional<gtsam::FastList<Key> >" },
            { "boost::optional<gtsam::FastMap<gtsam::Key,int> >&",
              "boost::optional<gtsam::FastMap<gtsam::Key, int> >" },
            { "boost::optional<gtsam::FastList<gtsam::Key> >&",
              "boost::optional<gtsam::FastList<gtsam::Key> >" },
            { "boost::optional<gtsam::FastMap<Key, int> >&",
              "boost::optional<gtsam::FastMap<Key, int> >" },
            { "boost::optional<gtsam::FastList<Key> >&",
              "boost::optional<gtsam::FastList<Key> >" },
            { "boost::optional<gtsam::FastMap<gtsam::Key, int> >&",
              "boost::optional<gtsam::FastMap<gtsam::Key, int> >" },
            { "boost::optional<gtsam::FastList<gtsam::Key> >&",
              "boost::optional<gtsam::FastList<gtsam::Key> >" },
            /* The same, without the reference.  The parser strips the
               reference of a parameter that it passes by const
               reference, and the optional is then spelled without
               the trailing "&". */
            { "boost::optional<gtsam::FastMap<Key,int> >",
              "boost::optional<gtsam::FastMap<Key, int> >" },
            { "boost::optional<gtsam::FastList<Key> >",
              "boost::optional<gtsam::FastList<Key> >" },
            { "boost::optional<gtsam::FastMap<gtsam::Key,int> >",
              "boost::optional<gtsam::FastMap<gtsam::Key, int> >" },
            { "boost::optional<gtsam::FastList<gtsam::Key> >",
              "boost::optional<gtsam::FastList<gtsam::Key> >" },
            { "boost::optional<gtsam::FastMap<Key, int> >",
              "boost::optional<gtsam::FastMap<Key, int> >" },
            { "boost::optional<gtsam::FastList<Key> >",
              "boost::optional<gtsam::FastList<Key> >" },
            { "boost::optional<gtsam::FastMap<gtsam::Key, int> >",
              "boost::optional<gtsam::FastMap<gtsam::Key, int> >" },
            { "boost::optional<gtsam::FastList<gtsam::Key> >",
              "boost::optional<gtsam::FastList<gtsam::Key> >" },
            /* The bare names, without the namespace. */
            { "boost::optional<FastMap<Key,int> >&",
              "boost::optional<gtsam::FastMap<Key, int> >" },
            { "boost::optional<FastList<Key> >&",
              "boost::optional<gtsam::FastList<Key> >" },
            { "boost::optional<FastMap<Key, int> >&",
              "boost::optional<gtsam::FastMap<Key, int> >" },
            { "boost::optional<FastList<Key> >&",
              "boost::optional<gtsam::FastList<Key> >" },
            /* The inner types on their own.  The parser resolves the
               optional of an unknown type to an optional of "void",
               and the inner type has to be named for it to be able to
               build the optional at all. */
            { "gtsam::FastMap<Key,int>", "std::map<gtsam::Key, int>" },
            { "gtsam::FastMap<Key, int>", "std::map<gtsam::Key, int>" },
            { "gtsam::FastMap<gtsam::Key,int>", "std::map<gtsam::Key, int>" },
            { "gtsam::FastMap<gtsam::Key, int>", "std::map<gtsam::Key, int>" },
            { "gtsam::FastList<Key>", "std::list<gtsam::Key>" },
            { "gtsam::FastList<gtsam::Key>", "std::list<gtsam::Key>" },
            { "FastMap<Key,int>", "std::map<gtsam::Key, int>" },
            { "FastMap<Key, int>", "std::map<gtsam::Key, int>" },
            { "FastList<Key>", "std::list<gtsam::Key>" },
        };
        for (String[] o : optionals) {
            infoMap.put(new Info(o[0])
                    .cppTypes(o[1])
                    .pointerTypes("Pointer")
                    .cast());
        }
        infoMap.put(new Info("gtsam::FastMap<Key,int>")
                .cppTypes("std::map<gtsam::Key, int>")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("gtsam::FastMap<Key, int>")
                .cppTypes("std::map<gtsam::Key, int>")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("gtsam::FastMap<gtsam::Key,int>")
                .cppTypes("std::map<gtsam::Key, int>")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("gtsam::FastMap<gtsam::Key, int>")
                .cppTypes("std::map<gtsam::Key, int>")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("gtsam::FastList<Key>")
                .cppTypes("std::list<gtsam::Key>")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("gtsam::FastList<gtsam::Key>")
                .cppTypes("std::list<gtsam::Key>")
                .pointerTypes("Pointer")
                .cast());

        /* ── The output parameters of ISAM2::marginalizeLeaves ─────
           The method takes two optional references to a vector of
           factor indices:

               boost::optional<FactorIndices&> marginalFactorsIndices;

           The optional holds a *reference*, and JavaCPP's optional
           adapter always holds a pointer, so there is no way to hand
           one over the JNI boundary.  The overload that takes them is
           therefore dropped, and the simpler one -- which takes only
           the keys to marginalize -- is left.

           The keys themselves are a FastList of keys, which is passed
           as a const reference.  It is carried as an opaque pointer
           that names the C++ type of the list. */
        infoMap.put(new Info("boost::optional<gtsam::FactorIndices&>")
                .pointerTypes("Pointer")
                .skip());
        infoMap.put(new Info("gtsam::FactorIndices")
                .cppTypes("gtsam::FactorIndices")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("gtsam::FastList<Key>")
                .cppTypes("gtsam::FastList<gtsam::Key>")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("gtsam::FastList<gtsam::Key>")
                .cppTypes("gtsam::FastList<gtsam::Key>")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("FastList<Key>")
                .cppTypes("gtsam::FastList<gtsam::Key>")
                .pointerTypes("Pointer")
                .cast());

        /* ── The nested types of ISAM2 ──────────────────────────────
           ISAM2 declares a set of nested types that its methods take
           and return:

               typedef GaussianFactorGraph::sharedFactor sharedFactor;
               typedef KeyVector::const_iterator Keys;
               enum EliminationTraitsType { DefaultEliminate, SequentialEliminate };
               typedef EliminationTraitsType (*Eliminate)(...);

           The nested typedefs are members of the class, so the parser
           emits the bare names, which do not denote any type in the
           generated shim.  Each of them is mapped onto the type it
           stands for. */
        infoMap.put(new Info("gtsam::ISAM2::sharedFactor")
                .cppTypes("boost::shared_ptr<gtsam::GaussianFactor>")
                .pointerTypes("Pointer")
                .annotations("@SharedPtr"));
        infoMap.put(new Info("gtsam::ISAM2Result")
                .cppTypes("gtsam::ISAM2Result")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("ISAM2Result")
                .cppTypes("gtsam::ISAM2Result")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("sharedFactor")
                .cppTypes("boost::shared_ptr<gtsam::GaussianFactor>")
                .pointerTypes("Pointer")
                .annotations("@SharedPtr"));
        infoMap.put(new Info("gtsam::ISAM2::Keys")
                .cppTypes("gtsam::KeySet")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("gtsam::GaussianFactorGraph::Keys")
                .cppTypes("gtsam::KeySet")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("Keys")
                .cppTypes("gtsam::KeySet")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("gtsam::ISAM2::EliminationTraitsType")
                .cppTypes("gtsam::ISAM2::EliminationTraitsType")
                .valueTypes("int")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("EliminationTraitsType")
                .cppTypes("gtsam::ISAM2::EliminationTraitsType")
                .valueTypes("int")
                .pointerTypes("Pointer")
                .cast());

        infoMap.put(new Info("gtsam::DoglegOptimizerImpl")
                .cppTypes("gtsam::DoglegOptimizerImpl")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("DoglegOptimizerImpl")
                .cppTypes("gtsam::DoglegOptimizerImpl")
                .pointerTypes("Pointer")
                .cast());

        /* The adaptation mode of the dogleg optimizer is a nested enum
           of the optimizer implementation:

               enum TrustRegionAdaptationMode { ... };

           It is passed by reference, and is carried as an opaque
           pointer that names the C++ type of the enum. */
        infoMap.put(new Info("gtsam::DoglegOptimizerImpl::TrustRegionAdaptationMode")
                .cppTypes("gtsam::DoglegOptimizerImpl::TrustRegionAdaptationMode")
                .pointerTypes("Pointer")
                .cast());
        infoMap.put(new Info("TrustRegionAdaptationMode")
                .cppTypes("gtsam::DoglegOptimizerImpl::TrustRegionAdaptationMode")
                .pointerTypes("Pointer")
                .cast());

        /* The elimination function of the Bayes trees is a std::function:

               typedef std::function<EliminationResult(const FactorGraphType&,
                                                      const Ordering&)> Eliminate;

           It is passed by reference, and is carried as an opaque
           pointer that names the C++ type of the function object.

           The default value of the parameter is the "DefaultEliminate"
           member of the elimination traits, which is a static member
           of a class template.  The name has to be qualified, or the
           generated shim does not compile. */
        String eliminateType = "std::function<gtsam::GaussianFactorGraph::EliminationResult(const gtsam::GaussianFactorGraph&, const gtsam::Ordering&)>";
        String[][] eliminates = {
            { "gtsam::Eliminate", eliminateType },
            { "Eliminate", eliminateType },
            { "gtsam::BayesTree<gtsam::GaussianFactorGraph>::Eliminate", eliminateType },
            // The same, with the namespace of the factor graph, which
            // is how the parser spells the type when it qualifies the
            // name for the default value of the parameter.
            { "gtsam::GaussianFactorGraph::Eliminate", eliminateType },
        };
        for (String[] e : eliminates) {
            infoMap.put(new Info(e[0])
                    .cppTypes(e[1])
                    .pointerTypes("Pointer")
                    .annotations("@Cast(\"const " + e[1] + "*\")"));
        }

        /* The elimination result and the elimination traits are nested
           types of the factor graph:

               typedef std::pair<boost::shared_ptr<ConditionalType>,
                                 boost::shared_ptr<_FactorType> > EliminationResult;
               typedef EliminationTraits<FactorGraphType> EliminationTraitsType;

           The names have to be qualified, because they are members of
           a class template and are not visible from the outside.  The
           entry has to carry the fully qualified name, so that the
           parser picks it up when it qualifies the name for the
           default value of the parameter. */
        String[][] eliminations = {
            { "gtsam::GaussianFactorGraph::EliminationResult",
              "gtsam::GaussianFactorGraph::EliminationResult" },
            { "gtsam::GaussianFactorGraph::EliminationTraitsType",
              "gtsam::GaussianFactorGraph::EliminationTraitsType" },
            { "gtsam::ISAM2::EliminationResult",
              "gtsam::GaussianFactorGraph::EliminationResult" },
            { "gtsam::ISAM2::EliminationTraitsType",
              "gtsam::GaussianFactorGraph::EliminationTraitsType" },
            { "gtsam::EliminationResult",
              "gtsam::GaussianFactorGraph::EliminationResult" },
            { "gtsam::EliminationTraitsType",
              "gtsam::GaussianFactorGraph::EliminationTraitsType" },
            { "EliminationResult",
              "gtsam::GaussianFactorGraph::EliminationResult" },
            { "EliminationTraitsType",
              "gtsam::GaussianFactorGraph::EliminationTraitsType" },
        };
        for (String[] e : eliminations) {
            infoMap.put(new Info(e[0])
                    .cppTypes(e[1])
                    .pointerTypes("Pointer")
                    .cast());
        }

        /* ── The nested option types of ISAM2Params ────────────────
           ISAM2Params names its options through nested typedefs:

               typedef boost::variant<ISAM2GaussNewtonParams,
                                      ISAM2DoglegParams> OptimizationParams;
               typedef boost::variant<double,
                                      FastMap<char, Vector>> RelinearizationThreshold;

           The typedefs are members of the class, so the parser emits
           the bare names "OptimizationParams" and
           "RelinearizationThreshold", which do not name any type in
           the generated shim.  Each of them is mapped onto the
           boost::variant it stands for.

           The variant is carried as an opaque pointer: a variant of
           two different types cannot be passed by value across the
           JNI boundary. */
        infoMap.put(new Info("gtsam::ISAM2Params::OptimizationParams")
                .cppTypes("boost::variant<gtsam::ISAM2GaussNewtonParams, gtsam::ISAM2DoglegParams>")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"boost::variant<gtsam::ISAM2GaussNewtonParams, gtsam::ISAM2DoglegParams>*\")"));
        infoMap.put(new Info("gtsam::ISAM2Params::RelinearizationThreshold")
                .cppTypes("boost::variant<double, gtsam::FastMap<char, gtsam::Vector> >")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"boost::variant<double, gtsam::FastMap<char, gtsam::Vector> >*\")"));
        infoMap.put(new Info("OptimizationParams")
                .cppTypes("boost::variant<gtsam::ISAM2GaussNewtonParams, gtsam::ISAM2DoglegParams>")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"boost::variant<gtsam::ISAM2GaussNewtonParams, gtsam::ISAM2DoglegParams>*\")"));
        infoMap.put(new Info("RelinearizationThreshold")
                .cppTypes("boost::variant<double, gtsam::FastMap<char, gtsam::Vector> >")
                .pointerTypes("Pointer")
                .annotations("@Cast(\"boost::variant<double, gtsam::FastMap<char, gtsam::Vector> >*\")"));

        /* The print-condition callbacks of NonlinearFactorGraph::printErrors
           and friends: std::function<bool(const gtsam::Factor*, double, size_t)>.

           The callback is passed as a const reference, so the shim has
           to hand over a std::function, not a plain pointer.  The
           "@Cast" names the C++ type of the function object.

           The name of the size type is spelled in both ways it occurs
           in GTSAM's headers: "size_t" in the declarations themselves,
           and "unsigned long" once the parser has resolved the type. */
        String[][] conditions = {
            { "std::function<bool(const gtsam::Factor*,double,size_t)>",
              "std::function<bool(const gtsam::Factor*, double, size_t)>" },
            { "std::function<bool(const gtsam::Factor*,double,unsigned long)>",
              "std::function<bool(const gtsam::Factor*, double, size_t)>" },
            { "std::function<bool(const gtsam::Factor*, double, size_t)>",
              "std::function<bool(const gtsam::Factor*, double, size_t)>" },
            { "std::function<bool(const gtsam::NonlinearFactor*,double,size_t)>",
              "std::function<bool(const gtsam::NonlinearFactor*, double, size_t)>" },
            { "std::function<bool(const gtsam::NonlinearFactor*,double,unsigned long)>",
              "std::function<bool(const gtsam::NonlinearFactor*, double, size_t)>" },
            { "std::function<bool(const gtsam::NonlinearFactor*, double, size_t)>",
              "std::function<bool(const gtsam::NonlinearFactor*, double, size_t)>" },
        };
        for (String[] c : conditions) {
            infoMap.put(new Info(c[0])
                    .cppTypes(c[1])
                    .pointerTypes("Pointer")
                    .cast());
        }

        /* The loss functions are returned by value and stored in
           shared pointers; the parser cannot handle the templated
           derived classes, so they are opaque pointers. */
        infoMap.put(new Info("gtsam::lossFunctions::LossFunction")
                .pointerTypes("Pointer")
                .skip());
        infoMap.put(new Info("gtsam::lossFunctions::HuberLoss")
                .pointerTypes("Pointer")
                .skip());
        infoMap.put(new Info("gtsam::lossFunctions::L1Loss")
                .pointerTypes("Pointer")
                .skip());
        infoMap.put(new Info("gtsam::lossFunctions::L2Loss")
                .pointerTypes("Pointer")
                .skip());
        infoMap.put(new Info("gtsam::lossFunctions::CauchyLoss")
                .pointerTypes("Pointer")
                .skip());
        infoMap.put(new Info("gtsam::lossFunctions::PseudoHuberLoss")
                .pointerTypes("Pointer")
                .skip());
        infoMap.put(new Info("gtsam::lossFunctions::SoftL1Loss")
                .pointerTypes("Pointer")
                .skip());
        infoMap.put(new Info("gtsam::lossFunctions::MarginalizedLoss")
                .pointerTypes("Pointer")
                .skip());

        /* The robust noise models wrap a loss function and are
           templated on the underlying noise model; they are carried
           as opaque pointers. */
        infoMap.put(new Info("gtsam::noiseModel::Robust")
                .pointerTypes("Pointer")
                .cast()
                .skip());

        /* ── The container types ──────────────────────────────────── */
        /* The standard containers that GTSAM returns by value.  They
           are carried as opaque pointers that name the C++ type of
           the container, so that the shim can allocate them.

           The pairs are the interesting ones:  GTSAM returns a
           std::pair from several methods (the dimensions of a pose,
           the axis and the angle of a rotation, ...), and JavaCPP
           needs the *complete* type name to be able to write

               new (std::nothrow) std::pair<A, B>(...)

           The separator between the two arguments differs from
           header to header, so both spellings are registered. */
        String[][] values = {
            { "std::pair<size_t,size_t>", "std::pair<size_t, size_t>" },
            { "std::pair<size_t, size_t>", "std::pair<size_t, size_t>" },
            { "std::pair<unsigned long,unsigned long>", "std::pair<size_t, size_t>" },
            { "std::pair<int,int>", "std::pair<int, int>" },
            { "std::pair<double,double>", "std::pair<double, double>" },
            { "std::pair<gtsam::Unit3,double>", "std::pair<gtsam::Unit3, double>" },
            { "std::pair<gtsam::Unit3, double>", "std::pair<gtsam::Unit3, double>" },
            { "std::pair<double,gtsam::Unit3>", "std::pair<double, gtsam::Unit3>" },
            { "std::pair<gtsam::Rot2,double>", "std::pair<gtsam::Rot2, double>" },
            { "std::pair<gtsam::Pose2,gtsam::Pose2>", "std::pair<gtsam::Pose2, gtsam::Pose2>" },
            { "std::pair<gtsam::Point2,gtsam::Point2>", "std::pair<gtsam::Point2, gtsam::Point2>" },
            { "std::pair<gtsam::Vector3,gtsam::Vector3>", "std::pair<gtsam::Vector3, gtsam::Vector3>" },
            /* The RQ decomposition of a rotation returns a matrix and
               a vector:

                   std::pair<Matrix3, Vector3> RQ(const Matrix3& A, ...);

               The parser cannot name the pair, because the two
               arguments of the template are spelled differently in
               different headers, and the shim then allocates an
               object of an incomplete type:

                   error: allocation of incomplete type 'void'

               The pair is named as the pair it is. */
            { "std::pair<Eigen::Matrix<double,3,3>,gtsam::Vector3>",
              "std::pair<Eigen::Matrix<double,3,3>, gtsam::Vector3>" },
            { "std::pair<Eigen::Matrix<double,3,3>, gtsam::Vector3>",
              "std::pair<Eigen::Matrix<double,3,3>, gtsam::Vector3>" },
            { "std::pair<gtsam::Matrix3,gtsam::Vector3>",
              "std::pair<Eigen::Matrix<double,3,3>, gtsam::Vector3>" },
            { "std::pair<gtsam::Matrix3, gtsam::Vector3>",
              "std::pair<Eigen::Matrix<double,3,3>, gtsam::Vector3>" },
            /* The QR elimination returns a conditional and a factor:

                   std::pair<boost::shared_ptr<GaussianConditional>,
                             boost::shared_ptr<JacobianFactor>>
                       EliminateQR(const GaussianFactorGraph& factors,
                                   const Ordering& keys);

               The pair is named as the pair it is. */
            { "std::pair<boost::shared_ptr<gtsam::GaussianConditional>,boost::shared_ptr<gtsam::JacobianFactor > >",
              "std::pair<boost::shared_ptr<gtsam::GaussianConditional>, boost::shared_ptr<gtsam::JacobianFactor> >" },
            { "std::pair<boost::shared_ptr<gtsam::GaussianConditional>,boost::shared_ptr<gtsam::JacobianFactor> >",
              "std::pair<boost::shared_ptr<gtsam::GaussianConditional>, boost::shared_ptr<gtsam::JacobianFactor> >" },
            { "std::pair<boost::shared_ptr<gtsam::GaussianConditional>, boost::shared_ptr<gtsam::JacobianFactor> >",
              "std::pair<boost::shared_ptr<gtsam::GaussianConditional>, boost::shared_ptr<gtsam::JacobianFactor> >" },
            { "std::pair<boost::shared_ptr<gtsam::ConditionalType>,boost::shared_ptr<gtsam::FactorType > >",
              "std::pair<boost::shared_ptr<gtsam::ConditionalType>, boost::shared_ptr<gtsam::FactorType> >" },
            /* The pair that the vector values are made of:

                   iterator insert(const std::pair<Key, Vector>& key_value);

               The parser cannot name the pair, so it carries it as an
               opaque pointer and the shim dereferences it as a void:

                   ptr->insert(*(const void*)ptr0)

               which the C++ compiler rejects with

                   error: ISO C++ does not allow indirection on operand
                          of type 'const void *'
                   error: no matching member function for call to 'insert'

               The pair is named as the pair it is. */
            { "std::pair<gtsam::Key,gtsam::Vector>",
              "std::pair<gtsam::Key, gtsam::Vector>" },
            { "std::pair<gtsam::Key, gtsam::Vector>",
              "std::pair<gtsam::Key, gtsam::Vector>" },
            { "std::pair<unsigned long long,gtsam::Vector>",
              "std::pair<gtsam::Key, gtsam::Vector>" },
            { "std::pair<unsigned long long, gtsam::Vector>",
              "std::pair<gtsam::Key, gtsam::Vector>" },
            { "std::list<gtsam::Point2>", "std::list<gtsam::Point2>" },
            { "std::list<gtsam::Point3>", "std::list<gtsam::Point3>" },
            { "std::list<double>", "std::list<double>" },
            { "std::list<gtsam::Key>", "std::list<gtsam::Key>" },
            { "boost::optional<gtsam::Point2>", "boost::optional<gtsam::Point2>" },
            { "boost::optional<gtsam::Point3>", "boost::optional<gtsam::Point3>" },
            { "boost::optional<gtsam::Pose2>", "boost::optional<gtsam::Pose2>" },
            { "boost::optional<gtsam::Pose3>", "boost::optional<gtsam::Pose3>" },
            { "boost::optional<gtsam::Rot2>", "boost::optional<gtsam::Rot2>" },
            { "boost::optional<gtsam::Rot3>", "boost::optional<gtsam::Rot3>" },
            { "boost::optional<double>", "boost::optional<double>" },
            { "boost::optional<int>", "boost::optional<int>" },
            { "boost::optional<bool>", "boost::optional<bool>" },
            { "boost::optional<size_t>", "boost::optional<size_t>" },
            { "boost::optional<gtsam::Matrix>", "boost::optional<gtsam::Matrix>" },
            { "boost::optional<gtsam::Vector>", "boost::optional<gtsam::Vector>" },
        };
        for (String[] v : values) {
            infoMap.put(new Info(v[0])
                    .cppTypes(v[1])
                    .pointerTypes("Pointer")
                    .cast());
        }

        /* ── The iterators of the containers ─────────────────────────
           The values of a GTSAM map are reached through iterators that
           are themselves built out of a boost::transform_iterator:

               typedef boost::transform_iterator<
                   std::function<KeyValuePair(const KeyValuePtrPair&)>,
                   KeyValueMap::iterator> iterator;

           The shim allocates the iterator by value, so it needs the
           complete type name.  The typedefs live inside the class,
           so the mapping has to be made for the qualified name, and
           for the bare name as well. */
        String[][] valueIterators = {
            { "gtsam::Values::iterator",
              "boost::transform_iterator<std::function<gtsam::Values::KeyValuePair(const gtsam::Values::KeyValuePtrPair&)>, gtsam::Values::KeyValueMap::iterator>" },
            { "gtsam::Values::const_iterator",
              "boost::transform_iterator<std::function<gtsam::Values::ConstKeyValuePair(const gtsam::Values::ConstKeyValuePtrPair&)>, gtsam::Values::KeyValueMap::const_iterator>" },
            { "gtsam::Values::reverse_iterator",
              "boost::transform_iterator<std::function<gtsam::Values::KeyValuePair(const gtsam::Values::KeyValuePtrPair&)>, gtsam::Values::KeyValueMap::reverse_iterator>" },
            { "gtsam::Values::const_reverse_iterator",
              "boost::transform_iterator<std::function<gtsam::Values::ConstKeyValuePair(const gtsam::Values::ConstKeyValuePtrPair&)>, gtsam::Values::KeyValueMap::const_reverse_iterator>" },
            { "gtsam::Values::KeyValuePair", "gtsam::Values::KeyValuePair" },
            { "gtsam::Values::ConstKeyValuePair", "gtsam::Values::ConstKeyValuePair" },
            { "gtsam::Values::KeyValuePtrPair", "gtsam::Values::KeyValuePtrPair" },
            { "gtsam::Values::ConstKeyValuePtrPair", "gtsam::Values::ConstKeyValuePtrPair" },
            { "gtsam::Values::KeyValueMap", "gtsam::Values::KeyValueMap" },
            { "gtsam::KeyValuePair", "gtsam::Values::KeyValuePair" },
            { "gtsam::ConstKeyValuePair", "gtsam::Values::ConstKeyValuePair" },
        };
        for (String[] v : valueIterators) {
            /* The cast is spelled out as an annotation, rather than
               requested with "cast()", because the parser adds a cast
               of its own whenever the C++ name of the type differs
               from the Java one -- and the two casts would then both
               end up on the method, which is not a legal Java
               annotation. */
            infoMap.put(new Info(v[0])
                    .cppTypes(v[1])
                    .pointerTypes("Pointer")
                    .annotations("@Cast(\"" + v[1] + "*\")"));
        }
        infoMap.put(new Info("std::vector<gtsam::Key>").pointerTypes("KeyVector").define());
        infoMap.put(new Info("std::vector<gtsam::Pose2>").pointerTypes("Pose2Vector").define());
        infoMap.put(new Info("std::vector<gtsam::Pose3>").pointerTypes("Pose3Vector").define());
        infoMap.put(new Info("std::vector<gtsam::Point2>").pointerTypes("Point2Vector").define());
        infoMap.put(new Info("std::vector<gtsam::Point3>").pointerTypes("Point3Vector").define());
        infoMap.put(new Info("std::vector<gtsam::Rot2>").pointerTypes("Rot2Vector").define());
        infoMap.put(new Info("std::vector<gtsam::Rot3>").pointerTypes("Rot3Vector").define());
        infoMap.put(new Info("std::vector<double>").pointerTypes("DoubleVector").define());
        infoMap.put(new Info("std::vector<int>").pointerTypes("IntVector").define());
        infoMap.put(new Info("std::vector<unsigned long>").pointerTypes("CLongVector").define());
        infoMap.put(new Info("std::vector<std::string>").pointerTypes("StringVector").define());

        /* ── The enumerations ─────────────────────────────────────────
           JavaCPP flattens the enumerators of a C++ enum into the
           global class, and represents the enum itself as an int.
           The Info entries therefore only have to keep the parser from
           trying to generate a peer class for them -- the "valueTypes"
           has to be the *Java* type (an int), not the C++ name, or the
           generated code would use "gtsam::JacobianType" as a Java
           type, which is not a legal identifier. */
        infoMap.put(new Info("gtsam::JacobianType")
                .valueTypes("int")
                .pointerTypes("@Cast(\"gtsam::JacobianType*\") Pointer")
                .cast()
                .cast());
        infoMap.put(new Info("gtsam::NoiseModelFactor::Result")
                .valueTypes("int")
                .pointerTypes("@Cast(\"gtsam::NoiseModelFactor::Result*\") Pointer")
                .cast()
                .cast());
        infoMap.put(new Info("gtsam::LinearFactorType")
                .valueTypes("int")
                .pointerTypes("@Cast(\"gtsam::LinearFactorType*\") Pointer")
                .cast()
                .cast());
        infoMap.put(new Info("gtsam::Ordering::OrderingMode")
                .valueTypes("int")
                .pointerTypes("@Cast(\"gtsam::Ordering::OrderingMode*\") Pointer")
                .cast()
                .cast());
        infoMap.put(new Info("gtsam::RobustLossType")
                .valueTypes("int")
                .pointerTypes("@Cast(\"gtsam::RobustLossType*\") Pointer")
                .cast()
                .cast());

        /* ── The members that are not part of the public API ──────── */
        infoMap.put(new Info("gtsam::NumericalIntegrationScheme").skip());
        infoMap.put(new Info("gtsam::Function").skip());

        /* The mixin templates that every Lie group and manifold
           inherits from.  JavaCPP copies the *members* of a base class
           into the derived one, and these two declare "print" and
           "equals" as pure virtual functions with default arguments.
           The copy comes out as

               public native @ByRef  print(); public native Pose2 print( setter);

           which is not valid Java: the setter's parameter type is
           missing.  The concrete classes declare print() and equals()
           themselves, so the mixins only add noise. */
        infoMap.put(new Info("gtsam::Testable").skip());
        infoMap.put(new Info("gtsam::Testable<>").skip());
        infoMap.put(new Info("gtsam::internal::LieGroupTraits").skip());
        infoMap.put(new Info("gtsam::internal::LieGroupTraits<>").skip());
        infoMap.put(new Info("gtsam::internal::LieGroup").skip());
        infoMap.put(new Info("gtsam::internal::LieGroup<>").skip());
        infoMap.put(new Info("gtsam::internal::Manifold").skip());
        infoMap.put(new Info("gtsam::internal::Manifold<>").skip());
        infoMap.put(new Info("gtsam::internal::Lie").skip());
        infoMap.put(new Info("gtsam::internal::Lie<>").skip());
        infoMap.put(new Info("gtsam::internal::GetDimension").skip());
        infoMap.put(new Info("gtsam::internal::GetDimension<>").skip());
        infoMap.put(new Info("gtsam::OptionalJacobian").skip());
        infoMap.put(new Info("gtsam::OptionalMatrix").skip());
        infoMap.put(new Info("gtsam::OptionalVector").skip());
        infoMap.put(new Info("gtsam::OptionalPose2").skip());
        infoMap.put(new Info("gtsam::OptionalPose3").skip());
        infoMap.put(new Info("gtsam::OptionalRot2").skip());
        infoMap.put(new Info("gtsam::OptionalRot3").skip());
        infoMap.put(new Info("gtsam::OptionalPoint2").skip());
        infoMap.put(new Info("gtsam::OptionalPoint3").skip());
        infoMap.put(new Info("gtsam::Matrix").skip());
        infoMap.put(new Info("gtsam::Vector").skip());
        infoMap.put(new Info("gtsam::Quaternion").skip());
        infoMap.put(new Info("gtsam::Rot3::AxisAngle").skip());
        infoMap.put(new Info("gtsam::Rot3::CayleyChart").skip());
        infoMap.put(new Info("gtsam::Rot3::ChartAtOrigin").skip());
        infoMap.put(new Info("gtsam::Rot2::ChartAtOrigin").skip());
        infoMap.put(new Info("gtsam::Pose3::ChartAtOrigin").skip());
        infoMap.put(new Info("gtsam::Pose2::ChartAtOrigin").skip());
        infoMap.put(new Info("gtsam::Cal3_S2").skip());
        infoMap.put(new Info("gtsam::Unit3").skip());
        infoMap.put(new Info("gtsam::Line3").skip());
        infoMap.put(new Info("gtsam::EssentialMatrix").skip());
    }
}
