/*
 * Opaque helper types for the GTSAM JavaCPP bindings.
 *
 * GTSAM passes Eigen's fixed-size matrices and vectors by value in a
 * large number of places (Pose2::transform, Rot3::Expmap, the noise
 * models, ...).  JavaCPP cannot represent an Eigen value as a Java
 * object, so each Eigen type is mapped onto the matching primitive
 * pointer type instead: a dense, row-major, contiguous block of
 * doubles or floats, which is exactly what the pointer points at.
 *
 * The classes below are never instantiated and never called; they only
 * give the parser a name to bind the declarations to.  Their layout is
 * irrelevant, since JavaCPP only ever passes the address around.
 */
#ifndef GTSAM_JAVACPP_OPAQUE_H
#define GTSAM_JAVACPP_OPAQUE_H

/* ── Eigen's fixed-size vectors and matrices ─────────────────────────
 *
 * The parser has to see a *class* for these types, because they appear
 * as by-value parameters and as struct members.  The member layout
 * matches the plain, unaligned Eigen layout: a dense, row-major array
 * of scalars with no padding, which is what
 * EIGEN_MAX_ALIGN_BYTES=0 / EIGEN_DONT_ALIGN produces.
 *
 * The scalar type is picked per declaration, so the same class name
 * cannot be reused for a double and a float matrix.  JavaCPP maps
 * each Eigen name onto a primitive pointer type anyway (see the
 * preset), so these declarations only need to exist and be
 * distinguishable by name.
 */

class EigenVector2d {
public:
    double data[2];
};

class EigenVector3d {
public:
    double data[3];
};

class EigenVector4d {
public:
    double data[4];
};

class EigenVector6d {
public:
    double data[6];
};

class EigenMatrix2d {
public:
    double data[4];
};

class EigenMatrix3d {
public:
    double data[9];
};

class EigenMatrix4d {
public:
    double data[16];
};

class EigenMatrix6d {
public:
    double data[36];
};

class EigenVector2f {
public:
    float data[2];
};

class EigenVector3f {
public:
    float data[3];
};

class EigenVector4f {
public:
    float data[4];
};

class EigenVector6f {
public:
    float data[6];
};

class EigenMatrix2f {
public:
    float data[4];
};

class EigenMatrix3f {
public:
    float data[9];
};

class EigenMatrix4f {
public:
    float data[16];
};

class EigenMatrix6f {
public:
    float data[36];
};

/* ── The dynamic-size Eigen types ────────────────────────────────────
 *
 * Eigen::VectorXd and Eigen::MatrixXd are vectors of doubles of
 * run-time length.  The parser cannot lay them out (the length is not
 * part of the type), so they are represented by the pointer to their
 * data, which is what JavaCPP passes anyway.
 */

class EigenVectorXd {
public:
    double *data;
};

class EigenMatrixXd {
public:
    double *data;
};

class EigenVectorXf {
public:
    float *data;
};

class EigenMatrixXf {
public:
    float *data;
};

/* ── The integer Eigen types ───────────────────────────────────────── */

class EigenVectorXi {
public:
    int *data;
};

class EigenMatrixXi {
public:
    int *data;
};

class EigenMatrix2Xi {
public:
    int data[4];
};

class EigenMatrix3Xi {
public:
    int data[9];
};

class EigenMatrix4Xi {
public:
    int data[16];
};

#endif  // GTSAM_JAVACPP_OPAQUE_H
