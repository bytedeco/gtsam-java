# GTSAM JavaCPP Bindings

Transpiled Java bindings for [GTSAM 4.2.0](https://github.com/borglab/gtsam) (Georgia Tech Smoothing and Mapping), organized as a standalone JavaCPP preset with committed native libraries. The Java API package is `org.bytedeco.gtsam` and the Maven artifact is `org.bytedeco:gtsam:4.2.0-1.5.14` (a formal release, no `-SNAPSHOT`).

GTSAM is a factor-graph optimization library used for SLAM, pose-graph optimization, bundle adjustment and state estimation. This repository exposes its geometry, noise models, values/containers, linear/nonlinear factor graphs, optimizers, marginals and SLAM factors to Java through JavaCPP 1.5.14.

## Repository layout

The pre-package and post-package directory structure is kept identical to the original transpilation workspace:

```
pom.xml                                   Maven build (two JARs)
src/gen/java/org/bytedeco/gtsam/          Generated JavaCPP glue classes
src/main/java/org/bytedeco/gtsam/presets/ JavaCPP preset and InfoMapper
src/main/resources/org/bytedeco/gtsam/include/
                                          C++ template-bridge helper headers
src/test/java/                            Test sources
scripts/                                  Build, header-patch and staging scripts
native/include/                           Committed GTSAM helper headers
native/gen/cpp/                           Generated JNI shim metadata
native/lib/linux-x86_64/                  Committed native runtime libraries
native/native-image/linux-x86_64/         GraalVM native-image metadata
examples/                                 SLAM demo, full-API stress suite, run script
docs/                                     Project notes
.github/workflows/                        CI workflow
```

The two Maven artifacts preserve the JavaCPP preset layout:

| Artifact | Coordinates | Contents |
|---|---|---|
| Java glue | `org.bytedeco:gtsam:4.2.0-1.5.14` | `org/bytedeco/gtsam/**` classes + helper headers |
| Native | `org.bytedeco:gtsam:4.2.0-1.5.14:linux-x86_64` | `org/bytedeco/gtsam/linux-x86_64/libjnigtsam.so`, `libgtsam.so.4.2.0`, `libmetis-gtsam.so`, Boost runtime, GraalVM metadata |

## Maven usage

```xml
<dependency>
  <groupId>org.bytedeco</groupId>
  <artifactId>gtsam</artifactId>
  <version>4.2.0-1.5.14</version>
</dependency>
```

The native classifier JAR is pulled in automatically on Linux x86_64. To declare it explicitly:

```xml
<dependency>
  <groupId>org.bytedeco</groupId>
  <artifactId>gtsam</artifactId>
  <version>4.2.0-1.5.14</version>
  <classifier>linux-x86_64</classifier>
</dependency>
```

## Build and install

Prerequisites: JDK 8+, Maven, a C++17 compiler (`g++`), and `patchelf` is only needed when rebuilding the native library from source. The committed `native/lib/linux-x86_64` runtime lets the build work without a local GTSAM/Boost source tree.

```bash
mvn -B install
```

This regenerates `libjnigtsam.so` from the checked-in preset and generated Java classes, links it against the committed `libgtsam.so.4.2.0`, and installs both `gtsam-4.2.0-1.5.14.jar` and `gtsam-4.2.0-1.5.14-linux-x86_64.jar` into `~/.m2/repository`.

To rebuild only the Java glue JAR without invoking the native compiler:

```bash
mvn -B install -Dgtsam.skip=true
```

### Rebuilding GTSAM itself (optional)

The committed native runtime is already linked and ready. If you want to rebuild `libgtsam.so.4.2.0` from the pristine GTSAM 4.2.0 source tree with Boost 1.92 and Eigen 3.4:

```bash
scripts/build_gtsam.sh <gtsam-4.2.0-src> <boost-1.92-home> <eigen-install>
scripts/prepare_parse_tree.sh <gtsam-4.2.0-src> <gtsam-4.2.0-parse>
scripts/stage_gtsam.sh <gtsam-4.2.0-src> <boost-1.92-home> <linkdir> linux-x86_64
```

`prepare_parse_tree.sh` copies the headers to a separate parse tree and patches only that copy via `patch_gtsam_headers.py`, so the ABI of the library the JNI shim links against is never altered.

## Stress tests and examples

```bash
mvn -B -f examples/pom.xml test-compile
examples/run-stress.sh
```

The suite contains:

- `GtsamPoseGraphSlamDemo` — 2D pose-graph SLAM with loop closure and a rendered result (`examples/gtsam-posegraph-slam.png` / `.svg`).
- `GtsamStressTest` — checks every bound API group against closed-form values: geometry (`Pose2`, `Pose3`, `Rot2`, `Rot3`, `Unit3`, `Cal3_S2`, `Line3`, `EssentialMatrix`, `NavState`), noise models and robust losses, `Values`, all `std::vector` and Eigen adapters, 2D/3D pose-graph optimization, marginals and covariances, Dogleg / Gauss-Newton / NCG optimizers, and 200 repeated LM optimizations to shake out leaks.

## Notes on the native runtime

- All ELF `RUNPATH` entries are normalized to `$ORIGIN`, so the JNI shim, GTSAM, Metis and Boost resolve each other from the same extracted cache directory. No absolute paths from the build machine remain.
- JavaCPP's `preload` list loads `gtsam`, `metis-gtsam` and the Boost runtime before `libjnigtsam.so`, so `$ORIGIN` lookup succeeds after extraction from the classifier JAR.
- Boost and Metis are bundled inside the classifier JAR so consumers do not need system Boost/Metis packages installed.

## License

Apache License 2.0. GTSAM itself is BSD-licensed by the Georgia Tech Robotics Group; see [GTSAM](https://github.com/borglab/gtsam).
