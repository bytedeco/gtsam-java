/*
 * Helper functions for the GTSAM JavaCPP bindings.
 *
 * A pose-graph program needs a few things that cannot be expressed in
 * the generated Java API, because they live in member function
 * templates of GTSAM's own classes:
 *
 *   1. FactorGraph::add / FactorGraph::push_back
 *        The factor graphs derive from "FactorGraph<FACTOR>", which is
 *        a template.  The templates are never instantiated on their
 *        own in the native library, so JavaCPP skips them, and with
 *        them the "add" and "push_back" methods.  A factor graph can
 *        therefore not be filled from Java.
 *
 *   2. Values::insert<Key, ValueType> and Values::at<ValueType>
 *        Both are member function templates.  The overloads that take
 *        a "gtsam::Value" are bound, but they need a "Value*", and a
 *        "Value" is an abstract class that JavaCPP cannot instantiate.
 *
 *   3. The shared_ptr of a factor.
 *        The factors are handed to the graph as a
 *        "boost::shared_ptr<NonlinearFactor>", and the copy has to
 *        be made in C++, where the dynamic type of the factor is
 *        known.  Copying the factor by value would slice it down to
 *        the abstract base class.
 *
 *   4. The second instantiation of a factor template.
 *        JavaCPP 1.5.14 instantiates at most one Info per template
 *        declaration, so only "PriorFactor<Pose2>" can be produced as a
 *        Java peer class; "PriorFactor<Pose3>" is dropped silently.
 *        The helper functions below take the measurement by value and
 *        build the factor in C++, so every instantiation is reachable
 *        from Java regardless.
 *
 * The functions below close the gap.  They are declared "inline", so
 * that the JNI shim -- which includes this header -- compiles them
 * into itself.  The native library does not have to export them.
 *
 * Every argument is a pointer, and every type is spelled out in full,
 * with its namespace: the JavaCPP parser resolves a name against the
 * namespace it is declared in, and this file is parsed on its own.
 */
#ifndef GTSAM_JAVACPP_HELPER_H
#define GTSAM_JAVACPP_HELPER_H

#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>

#include <boost/make_shared.hpp>
#include <boost/shared_ptr.hpp>

namespace gtsam {
namespace javacpp {

/* ── Adding a factor to a nonlinear factor graph ──────────────────────
 *
 * The graph takes a "boost::shared_ptr<NonlinearFactor>".  The factor
 * is built in C++ from the measurement, so that the graph owns it and
 * the dynamic type of the factor is the one the caller asked for. */

inline void addPriorFactorPose2(gtsam::NonlinearFactorGraph* graph,
                                gtsam::Key key,
                                const gtsam::Pose2* prior,
                                const gtsam::SharedNoiseModel* model) {
  graph->push_back(
      boost::make_shared<gtsam::PriorFactor<gtsam::Pose2> >(key, *prior, *model));
}

inline void addPriorFactorPose3(gtsam::NonlinearFactorGraph* graph,
                                gtsam::Key key,
                                const gtsam::Pose3* prior,
                                const gtsam::SharedNoiseModel* model) {
  graph->push_back(
      boost::make_shared<gtsam::PriorFactor<gtsam::Pose3> >(key, *prior, *model));
}

inline void addBetweenFactorPose2(gtsam::NonlinearFactorGraph* graph,
                                  gtsam::Key key1, gtsam::Key key2,
                                  const gtsam::Pose2* measured,
                                  const gtsam::SharedNoiseModel* model) {
  graph->push_back(
      boost::make_shared<gtsam::BetweenFactor<gtsam::Pose2> >(key1, key2, *measured, *model));
}

inline void addBetweenFactorPose3(gtsam::NonlinearFactorGraph* graph,
                                  gtsam::Key key1, gtsam::Key key2,
                                  const gtsam::Pose3* measured,
                                  const gtsam::SharedNoiseModel* model) {
  graph->push_back(
      boost::make_shared<gtsam::BetweenFactor<gtsam::Pose3> >(key1, key2, *measured, *model));
}

/* ── Reading and writing a pose in a Values ──────────────────────────
 *
 * The "insert" and "at" of Values are member function templates, so
 * they have no Java binding.  These are their counterparts for the
 * pose types that a pose graph is made of. */

inline void insertPose2(gtsam::Values* values, gtsam::Key key,
                        const gtsam::Pose2* value) {
  values->insert(key, *value);
}

inline void insertPose3(gtsam::Values* values, gtsam::Key key,
                        const gtsam::Pose3* value) {
  values->insert(key, *value);
}

inline void getPose2(const gtsam::Values* values, gtsam::Key key,
                     gtsam::Pose2* value) {
  *value = values->at<gtsam::Pose2>(key);
}

inline void getPose3(const gtsam::Values* values, gtsam::Key key,
                     gtsam::Pose3* value) {
  *value = values->at<gtsam::Pose3>(key);
}

/* ── The Jacobian of a relative motion ───────────────────────────────────
 *
 * The Jacobian of a factor is the part of the library that a
 * transcription is most likely to get wrong: it is computed by the
 * inline code of the headers, so the shim computes its own copy of
 * it, and a difference in the way the two copies are compiled shows
 * up here first.
 *
 * This function returns the Jacobian of the relative motion between
 * two poses, as a pair of row-major 3x3 matrices.  The two buffers
 * have to hold nine doubles each. */

inline void betweenJacobian2(const gtsam::Pose2* p1, const gtsam::Pose2* p2,
                             double* H1, double* H2) {
  Eigen::MatrixXd h1;
  Eigen::MatrixXd h2;
  gtsam::traits<gtsam::Pose2>::Between(*p1, *p2, h1, h2);
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      H1[i * 3 + j] = h1(i, j);
      H2[i * 3 + j] = h2(i, j);
    }
  }
}

/* ── The Jacobian of a factor, as the library computes it ───────────────
 *
 * The factor of a relative motion is linearised by the library, but
 * the "evaluateError" of the factor is inline code of the header, so
 * the shim compiles its own copy of it.  This function returns the
 * Jacobian of that copy, so that it can be compared with the one the
 * library computes.
 *
 * The two buffers have to hold nine doubles each. */

inline void betweenFactorJacobian2(const gtsam::Pose2* p1, const gtsam::Pose2* p2,
                                   const gtsam::Pose2* measured,
                                   double* H1, double* H2) {
  gtsam::BetweenFactor<gtsam::Pose2> factor(0, 1, *measured);
  Eigen::MatrixXd h1;
  Eigen::MatrixXd h2;
  factor.evaluateError(*p1, *p2, h1, h2);
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      H1[i * 3 + j] = h1(i, j);
      H2[i * 3 + j] = h2(i, j);
    }
  }
}

}  // namespace javacpp
}  // namespace gtsam

#endif  // GTSAM_JAVACPP_HELPER_H
