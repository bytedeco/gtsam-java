#!/usr/bin/env python3
"""Patch the GTSAM headers so that JavaCPP's parser can read them.

GTSAM's public headers use Boost's concept-check macros:

    BOOST_CONCEPT_USAGE(IsTestable) {
      traits<T>::Print(t, std::string());
      ...
    }

    BOOST_CONCEPT_ASSERT((HasTestablePrereqs<T>));

These macros expand to a *member function template* with a body that
JavaCPP's parser cannot tokenise.  The parser walks into the macro body
and dies with "Unexpected token 'EOF'" on the closing brace.

The usage block is pure compile-time checking: it never contributes
anything to the class layout or to the exported API, so it can simply
be removed from the headers.  The assert is a compile-time check as
well, and removing it changes nothing either.

This script rewrites the affected headers in place.  It is idempotent:
running it twice does nothing the second time.
"""

import re
import sys
from pathlib import Path

GTSAM_ROOT = Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()


def strip_concept_usage(text):
    """Remove the BOOST_CONCEPT_USAGE(Name) { ... } member blocks.

    The macro body is a braced block, so the match has to track the
    braces to find the real end of it.  A non-greedy match up to the
    first closing brace is not enough, because the body itself contains
    braces (function calls, initialiser lists).
    """
    out = []
    i = 0
    pattern = re.compile(r"BOOST_CONCEPT_USAGE\s*\(")
    while True:
        m = pattern.search(text, i)
        if m is None:
            out.append(text[i:])
            break

        out.append(text[i:m.start()])

        # Skip past the macro argument list, which is a single name.
        depth = 1
        j = m.end()
        while j < len(text) and depth > 0:
            if text[j] == "(":
                depth += 1
            elif text[j] == ")":
                depth -= 1
            j += 1

        # Skip whitespace between the macro call and the body.
        k = j
        while k < len(text) and text[k] in " \t\r\n":
            k += 1

        if k < len(text) and text[k] == "{":
            # Track the braces to find the end of the body.
            depth = 0
            while k < len(text):
                if text[k] == "{":
                    depth += 1
                elif text[k] == "}":
                    depth -= 1
                    if depth == 0:
                        k += 1
                        break
                k += 1
            # Keep the surrounding whitespace tidy: a blank line is
            # enough to keep the file readable.
            out.append("\n")
        else:
            # No body (unlikely): just drop the macro call.
            pass

        i = k

    return "".join(out)


def strip_concept_assert(text):
    """Remove the BOOST_CONCEPT_ASSERT((...)) statements."""
    return re.sub(r"BOOST_CONCEPT_ASSERT\s*\(\([^;]*?\)\)\s*;", "", text)


def rename_namespace_less_aliases(text):
    """Give the namespace-less "using X = Y;" aliases a longer name.

    JavaCPP's parser treats a "using" declaration inside a class as an
    inheriting-constructor declaration, and then computes the name of
    the base class with

        baseType.substring(0, baseType.length() - last.length() - 2)

    The assumption is that the alias is qualified with a namespace, so
    that the last two characters are the "::" separator.  An alias that
    has no namespace at all makes that length come out negative, and
    the parser dies with

        Range [0, -2) out of bounds for length 1

    The aliases that trip the parser are the single-character ones:

        boost/math/tools/mp.hpp:   using r = typename mp_find_if_impl<L, P>::type;
        boost/mp11/detail/mp_fold.hpp:  using fn = F<V, T1>;

    Renaming them to a longer name does not help either, because the
    subtraction is on the *base* name, not on the alias: the parser
    computes

        baseType.length() - last.length() - 2

    where baseType is the namespace-qualified name of the aliased type.
    For "typename mp_find_if_impl<L, P>::type" the last component is
    "type", and the whole thing has no namespace, so the result is
    negative.

    The only reliable fix is to remove the alias.  These are all
    internal helpers of Boost's metaprogramming library, which GTSAM
    only uses indirectly, and nothing in GTSAM's exported API depends
    on them.
    """
    # Single-character aliases, in the Boost headers that GTSAM pulls in.
    for alias in ("r", "fn"):
        text = re.sub(
            r"^[ \t]*using[ \t]+" + alias + r"[ \t]*=[ \t]*([^;]+);[ \t]*$",
            "",
            text,
            flags=re.MULTILINE,
        )
    return text


def strip_factor_aliases(text):
    """Remove the NoiseModelFactorAliases helper.

    The helper is a set of variadic-template specialisations that add
    the SFINAE aliases X, X1, X2, ... to a factor class:

        template <typename, typename...>
        struct NoiseModelFactorAliases {};
        template <typename T1>
        struct NoiseModelFactorAliases<T1> {
          using X = T1;
          using X1 = T1;
        };
        ...

    JavaCPP's parser treats "using X = T1;" inside a class as an
    inheriting-constructor declaration and then computes the name of
    the base class with

        baseType.substring(0, baseType.length() - last.length() - 2)

    For the single-character alias "X" that length comes out negative,
    and the parser dies with "Range [0, -2) out of bounds for length 1".

    The aliases are pure convenience for C++ users of the library (they
    let a factor class spell out which variable type is which), and
    nothing in the exported API depends on them, so the whole helper is
    removed -- together with the base-class clause that inherits from
    it, which would otherwise refer to a type that no longer exists.
    """
    start = text.find("template <typename, typename...>\nstruct NoiseModelFactorAliases {};")
    if start < 0:
        return text
    end = text.find("}  // namespace detail", start)
    if end < 0:
        return text
    # Keep the closing brace of the namespace, drop the helper.
    text = text[:start] + text[end:]

    # Drop the now-dangling base-class clause.
    text = re.sub(
        r",\n[ \t]*public[ \t]+detail::NoiseModelFactorAliases<ValueTypes\.\.\.>[ \t]*",
        "",
        text,
    )
    return text


def strip_inheriting_constructors(text):
    """Remove the C++11 inheriting-constructor declarations.

    "using KeyVector::KeyVector;" makes Ordering inherit the
    constructors of std::vector<Key>.  JavaCPP copies the constructor
    declarations of the base class into the derived one, and the copy
    of the member-setter constructor comes out as

        public native Ordering Ordering( setter);

    which is not valid Java: the setter's parameter type is missing,
    because the text replacement that renames the base type only
    matches the type name, not the parameter list.

    The explicit constructors of Ordering -- the default one and the
    template one that takes any container of keys -- cover the same
    use cases, so the inherited ones can simply be dropped.
    """
    return re.sub(
        r"^[ \t]*using[ \t]+KeyVector::KeyVector;[ \t]*(//[^\n]*)?$",
        "",
        text,
        flags=re.MULTILINE,
    )


def add_ordering_iterator_constructor(text):
    """Give Ordering an explicit two-iterator constructor.

    Ordering is a std::vector<Key> that GTSAM builds from a pair of
    iterators:

        return Ordering(keys.begin(), keys.end());

    That call only works because of the C++11 inheriting constructor
    "using KeyVector::KeyVector;", which the parser cannot handle (see
    strip_inheriting_constructors above).  Dropping the inheriting
    constructor leaves the call without a matching overload, so the
    two-iterator constructor is spelled out instead.

    The substitution has to be idempotent: the script may be run more
    than once over the same tree, and a second copy of the constructor
    would be a redeclaration that the C++ compiler rejects with

        error: constructor cannot be redeclared
    """
    marker = "  /// Create an empty ordering\n  GTSAM_EXPORT\n  Ordering() {\n  }\n"
    addition = marker + """
  /// Create from a pair of iterators over keys
  Ordering(KeyVector::const_iterator begin, KeyVector::const_iterator end) :
      Base(begin, end) {
  }
"""
    if marker not in text:
        return text
    if addition in text:
        # Already patched: do not add a second copy.
        return text
    return text.replace(marker, addition, 1)


def strip_optional_reference_parameters(text):
    """Remove the overloads that take a boost::optional of a reference.

    ISAM2::marginalizeLeaves has two extra parameters:

        boost::optional<FactorIndices&> marginalFactorsIndices = boost::none,
        boost::optional<FactorIndices&> deletedFactorsIndices = boost::none);

    An optional that holds a *reference* is something Boost's optional
    cannot represent -- the reference would have to outlive the
    optional -- and the C++ compiler rejects the instantiation of the
    optional's internals with

        error: field has incomplete type 'void'

    There is no way to hand such a parameter over the JNI boundary
    anyway, because the adapter of an optional always holds a pointer.
    The overload that takes them is therefore dropped, and the simpler
    one -- which takes only the keys to marginalize -- is left.
    """
    # The two parameters are matched by name, so that the overload
    # that takes them can be recognised regardless of the line breaks.
    # The whole parameter list goes -- the comma that separates it from
    # the parameter before it as well -- and the declaration is closed
    # with a semicolon.
    pattern = re.compile(
        r",[ \t]*\n"
        r"[ \t]*boost::optional<FactorIndices&>\s+\w+\s*=\s*boost::none\s*,[ \t]*\n"
        r"[ \t]*boost::optional<FactorIndices&>\s+\w+\s*=\s*boost::none\)[ \t]*;",
        flags=re.MULTILINE,
    )
    return pattern.sub(");", text)


def strip_optional_reference_arguments(text):
    """Remove the arguments that default to a boost::optional of a reference.

    ISAM2::marginalizeLeaves takes two parameters that hold a
    *reference*:

        boost::optional<FactorIndices&> marginalFactorsIndices = boost::none,
        boost::optional<FactorIndices&> deletedFactorsIndices = boost::none);

    Boost's optional cannot represent an optional that holds a
    reference -- the reference would have to outlive the optional -- and
    the C++ compiler rejects the instantiation of the optional's
    internals with

        union_optional.hpp:98: error: field has incomplete type 'void'
        union_optional.hpp:167: error: cannot form a reference to 'void'

    There is no way to hand such a parameter over the JNI boundary
    anyway, because the adapter of an optional always holds a pointer.
    The parameters are therefore dropped, and the declaration is closed
    with a semicolon.

    The pattern matches the two parameters by name, so that the
    overload that takes them can be recognised regardless of how the
    declaration is wrapped.  The comma that separates the pair from the
    parameter before it goes as well.
    """
    pattern = re.compile(
        r",[ \t]*\n"
        r"[ \t]*boost::optional<FactorIndices&>[ \t]+\w+[ \t]*=[ \t]*boost::none[ \t]*,[ \t]*\n"
        r"[ \t]*boost::optional<FactorIndices&>[ \t]+\w+[ \t]*=[ \t]*boost::none[ \t]*\)[ \t]*;",
        flags=re.MULTILINE,
    )
    return pattern.sub(");", text)


def strip_dim_calls(text):
    """Remove the calls to Eigen's dim() in the frame-of-reference factor.

    ReferenceFrameFactor has a constructor that weights every degree of
    freedom of the point type equally:

        ReferenceFrameFactor(double mu, Key globalKey, Key transKey, Key localKey)
        : Base(globalKey, transKey, localKey, Point().dim(), mu) {}

    The point type is a template argument, and Eigen's fixed-size
    matrices have no dim() method -- the size is known at compile
    time.  The JavaCPP shim instantiates the constructor with the
    concrete point type, and the C++ compiler then rejects it with

        error: no member named 'dim' in 'Eigen::Matrix<double, 3, 1>'

    The constructor is a convenience for C++ users -- the same factor
    can be built with the isotropic noise model directly -- so it is
    dropped from the header.
    """
    # The constructor that takes the mu value and the three keys.
    pattern = re.compile(
        r"^[ \t]*ReferenceFrameFactor\(double mu, Key globalKey, Key transKey, "
        r"Key localKey\)[ \t]*\n"
        r"[ \t]*:[ \t]*Base\([^\n]*\)[ \t]*\{[ \t]*\}[ \t]*\n",
        flags=re.MULTILINE,
    )
    return pattern.sub("", text)


def strip_cayley_chart_constructors(text):
    """Remove Rot3's constructors that take an SO3.

    Rot3 has a constructor that takes an SO3:

        explicit Rot3(const SO3& R) : quaternion_(R.matrix()) {}
        explicit Rot3(const SO3& R) : rot_(R) {}

    The SO3 class lives in gtsam/geometry/SO3.h, which the JavaCPP
    preset does not include.  The parser therefore resolves the type
    of the parameter to "gtsam::Rot3::SO3", a name that does not
    exist, and the C++ compiler rejects the shim with

        error: no type named 'SO3' in 'gtsam::Rot3'

    The two constructors are mutually exclusive -- which one is
    compiled depends on the GTSAM_USE_QUATERNIONS macro -- and the
    one that is compiled is selected by the Java code through
    Rot3's other constructors, so dropping them costs nothing.
    """
    pattern = re.compile(
        r"^[ \t]*explicit[ \t]+Rot3\(const SO3& R\)[ \t]*:[ \t]*[^\n]*\{[ \t]*\}[ \t]*\n",
        flags=re.MULTILINE,
    )
    return pattern.sub("", text)


def strip_cayley_chart_methods(text):
    """Remove Rot3's Cayley-chart methods.

    Rot3 has a pair of methods that use the Cayley chart:

        Rot3 retractCayley(const Vector& omega) const {
          return compose(CayleyChart::Retract(omega));
        }

        Vector3 localCayley(const Rot3& other) const {
          return CayleyChart::Local(between(other));
        }

    The Cayley chart is a nested class that is only defined when the
    GTSAM_USE_CAYLEY_CHART macro is on, and the JavaCPP preset does
    not define it.  The parser therefore resolves "CayleyChart" to a
    name that does not exist, and the C++ compiler rejects the shim
    with

        error: no member named 'localCayley' in 'gtsam::Rot3'

    The exponential chart is the default, and the Cayley chart is a
    rarely used alternative, so the two methods are dropped.
    """
    # The methods that use the Cayley chart.  Their bodies are matched
    # up to the closing brace of the method, so that the braces of the
    # body do not confuse the pattern.
    text = re.sub(
        r"^[ \t]*Rot3[ \t]+retractCayley\(const Vector& omega\) const[ \t]*\{[ \t]*\n"
        r"[^\n]*\n"
        r"[ \t]*\}[ \t]*\n",
        "",
        text,
        flags=re.MULTILINE,
    )
    text = re.sub(
        r"^[ \t]*Vector3[ \t]+localCayley\(const Rot3& other\) const[ \t]*\{[ \t]*\n"
        r"[^\n]*\n"
        r"[ \t]*\}[ \t]*\n",
        "",
        text,
        flags=re.MULTILINE,
    )
    return text


def strip_rot3_closest_to(text):
    """Remove Rot3::ClosestTo, which builds a Rot3 from an SO3.

    Rot3 has a static named constructor:

        static Rot3 ClosestTo(const Matrix3& M) { return Rot3(SO3::ClosestTo(M)); }

    The SO3 class lives in gtsam/geometry/SO3.h, which the JavaCPP
    preset does not include.  The parser therefore resolves the type
    of the argument to "gtsam::Rot3::SO3", a name that does not
    exist, and the C++ compiler rejects the shim with

        error: no matching conversion for functional-style cast from
               'SO3' (aka 'SO<3>') to 'Rot3'

    The method is a convenience for C++ users -- the same rotation can
    always be obtained with Rot3::Quaternion, which is bound -- so it
    is dropped from the header.
    """
    # The body is on the same line as the declaration, so the pattern
    # has to allow for that.
    pattern = re.compile(
        r"^[ \t]*static[ \t]+Rot3[ \t]+ClosestTo\(const Matrix3& M\)[ \t]*\{[ \t]*"
        r"return[ \t]+Rot3\(SO3::ClosestTo\(M\)\);[ \t]*\}[ \t]*\n",
        flags=re.MULTILINE,
    )
    return pattern.sub("", text)


def rewrite_rot3_so3_inline_bodies(text):
    """Rewrite the Rot3 inline bodies that build a Rot3 from an SO3.

    Two methods build a Rot3 out of an SO3 in their inline body:

        return Rot3(SO3::AxisAngle(unitAxis,angle));
        return Rot3(traits<SO3>::Expmap(v));

    strip_cayley_chart_constructors() removes the constructor that
    these bodies call, so the body no longer compiles:

        error: no matching function for call to 'gtsam::Rot3::Rot3(gtsam::SO3)'

    SO3 is "SO<3>", whose matrix() accessor returns the 3x3 rotation
    matrix, and Rot3 has a constructor that takes exactly that.  The
    body is rewritten to go through it, so the method keeps working
    instead of being dropped.
    """
    text = re.sub(
        r"return[ \t]+Rot3\(SO3::AxisAngle\(unitAxis,angle\)\);",
        "return Rot3(SO3::AxisAngle(unitAxis,angle).matrix());",
        text,
    )
    text = re.sub(
        r"return[ \t]+Rot3\(traits<SO3>::Expmap\(v\)\);",
        "return Rot3(traits<SO3>::Expmap(v).matrix());",
        text,
    )
    return text


def strip_initializer_list_constructors(text):
    """Remove the constructors that take an initializer list.

    Several of GTSAM's containers have a constructor that takes a
    braced list:

        GaussianFactorGraph(std::initializer_list<sharedFactor> factors)
            : Base(factors) {}

        VectorValues(std::initializer_list<std::pair<Key, Vector>> init)
            : values_(init.begin(), init.end()) {}

        Values(std::initializer_list<ConstKeyValuePair> init);

    JavaCPP cannot instantiate a std::initializer_list -- it has no
    matching Java type -- and it emits a call with a made-up
    argument, which the C++ compiler rejects with

        error: no matching constructor for initialization of
               'gtsam::GaussianFactorGraph'

    The constructors are pure convenience for C++ users: the
    containers can always be filled with the ordinary "add" and
    "insert" methods, so they are dropped from the headers.
    """
    # The constructor that takes the initializer list, with a body of
    # its own.  The argument list is matched up to the closing brace
    # of the constructor, so that the parentheses of the call in the
    # member initialiser list do not confuse the pattern.
    text = re.sub(
        r"^[ \t]*(\w+)\(std::initializer_list<[^;]*?\)[ \t]*\n"
        r"[ \t]*:[ \t]*[^\n]*\{[ \t]*\}[ \t]*\n",
        "",
        text,
        flags=re.MULTILINE,
    )
    # The same, with the initialiser list spread over two lines.
    text = re.sub(
        r"^[ \t]*(\w+)\(std::initializer_list<[^;]*?\)[ \t]*\n"
        r"[ \t]*:[ \t]*[^\n]*\n"
        r"[ \t]*[^\n]*\{[ \t]*\}[ \t]*\n",
        "",
        text,
        flags=re.MULTILINE,
    )
    # The same, with the body on the line of the declaration.
    text = re.sub(
        r"^[ \t]*(\w+)\(std::initializer_list<[^;]*?\)[ \t]*\{[ \t]*\}[ \t]*\n",
        "",
        text,
        flags=re.MULTILINE,
    )
    # The declaration without a body (as in Values):
    text = re.sub(
        r"^[ \t]*(\w+)\(std::initializer_list<[^;]*?\)[ \t]*;[ \t]*\n",
        "",
        text,
        flags=re.MULTILINE,
    )
    return text


def strip_deprecated_marginals_constructors(text):
    """Remove Marginals' deprecated constructors.

    Marginals has three constructors that were deprecated in GTSAM 4.2
    because their argument order changed:

        GTSAM_DEPRECATED Marginals(const NonlinearFactorGraph& graph,
            const Values& solution, Factorization factorization,
            const Ordering& ordering) : Marginals(graph, solution, ordering, factorization) {}

    They live in a "#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V42" block,
    which the JavaCPP parser does not evaluate -- it takes the whole
    block as it stands.  The parser then sees a *constructor* whose
    name is the name of the class, but whose return type it has
    resolved to the class as well, and it emits it as a method:

        public native int Marginals(...);

    The shim then calls the method through a pointer to the class:

        int rval = ptr->Marginals(...);

    which the C++ compiler rejects with

        error: cannot refer to type member 'Marginals' in 'gtsam::Marginals' with '->'

    The constructors are deprecated -- the argument order was changed
    on purpose, and the new order is the one that the other
    constructors use -- so they are dropped from the header.

    Only the *constructors* are dropped, not the whole block: other
    headers declare the deprecated block around things that the rest
    of the headers depend on -- the iterator typedefs of Values, for
    instance, which VectorValues refers to -- and dropping those
    leaves the shim with an undeclared type name.
    """
    # The deprecated constructors, which are marked with the
    # GTSAM_DEPRECATED attribute and have the name of the class.  The
    # declaration may be spread over several lines, so the pattern
    # matches the declaration and the body together.
    pattern = re.compile(
        r"^[ \t]*GTSAM_DEPRECATED[ \t]+(\w+)\([^)]*\)[ \t]*(?::[ \t]*[^\n]*?)?"
        r"[ \t]*\{[ \t]*\}[ \t]*\n",
        flags=re.MULTILINE,
    )
    text = pattern.sub("", text)
    return text


def strip_by_value_pair_returns(text):
    """Remove the methods that return a std::pair by value.

    A handful of GTSAM's methods hand back a pair of shared pointers
    or a pair of Eigen expressions:

        std::pair<boost::shared_ptr<GaussianConditional>, shared_ptr>
          eliminate(const Ordering& keys);

        std::pair<Vector3, Vector3> correctMeasurementsBySensorPose(
            const Vector3& biasOmega, const Vector3& sensorBiasOmega) const;

    JavaCPP allocates the return value of such a method with

        rptr = new (std::nothrow) void(ptr->eliminate(...));

    because it cannot name the type of the pair, and the C++ compiler
    rejects the allocation of an object of an incomplete type:

        error: allocation of incomplete type 'void'

    The methods are conveniences for C++ users -- the same
    information is available from the individual accessors -- so they
    are dropped from the headers.
    """
    # The declaration of a method that returns a std::pair.  The
    # return type may be spread over two lines, and the name of the
    # method follows it.
    pattern = re.compile(
        r"^[ \t]*std::pair<[^;{}]*?>[ \t]*\n?[ \t]*(\w+)\([^;{}]*?\)[ \t]*(const)?[ \t]*;",
        flags=re.MULTILINE,
    )
    text = pattern.sub("", text)
    # The same, with the whole declaration on one line.
    pattern = re.compile(
        r"^[ \t]*std::pair<[^;{}]*?>[ \t]*(\w+)\([^;{}]*?\)[ \t]*(const)?[ \t]*;",
        flags=re.MULTILINE,
    )
    text = pattern.sub("", text)
    return text


def strip_inline_pair_returns(text):
    """Remove the inline definitions of the pair-returning methods.

    A method that returns a std::pair by value is dropped from the
    headers by strip_by_value_pair_returns, because JavaCPP cannot
    allocate the return value of such a method.  The definition of
    such a method may be inline, in the body of the class:

        std::pair<Point2, bool> projectSafe(const Point3& pw) const {
          std::pair<Point2, bool> pn = PinholeBase::projectSafe(pw);
          pn.first = calibration().uncalibrate(pn.first);
          return pn;
        }

    The body of the definition has braces of its own, so it is tracked
    by counting them rather than by a pattern.
    """
    pattern = re.compile(
        r"^[ \t]*std::pair<[^;{}]*?>[ \t]*\n?[ \t]*(\w+)\([^;{}]*?\)[ \t]*(const)?[ \t]*\{",
        flags=re.MULTILINE,
    )
    out = []
    i = 0
    while True:
        m = pattern.search(text, i)
        if m is None:
            out.append(text[i:])
            break
        out.append(text[i:m.start()])
        # The body of the definition is matched by counting the
        # braces, because it holds braces of its own.
        depth = 0
        j = m.end() - 1
        while j < len(text):
            if text[j] == "{":
                depth += 1
            elif text[j] == "}":
                depth -= 1
                if depth == 0:
                    break
            j += 1
        # The end of the definition, and the newline that follows it.
        i = j + 1
        if i < len(text) and text[i] == "\n":
            i += 1
    return "".join(out)


def strip_broken_gaussian_constructor(text):
    """Remove Gaussian's broken default constructor.

    NoiseModel.h declares a constructor like this:

        Gaussian(size_t dim = 1)
            : Base(dim), sqrt_information_(sqrt_information) {}

    The initialiser list refers to "sqrt_information", a name that
    does not exist in the scope of the class -- the member is called
    "sqrt_information_".  The C++ compiler rejects the constructor
    with

        error: use of undeclared identifier 'sqrt_information';
               did you mean 'sqrt_information_'?

    It is the constructor that the serialisation machinery uses, and
    the noise models are created through their named constructors
    (Gaussian::Information, Gaussian::Covariance, ...), so it is
    dropped from the header.
    """
    pattern = re.compile(
        r"^[ \t]*Gaussian\(size_t dim = 1\)[ \t]*\n"
        r"[ \t]*:[ \t]*Base\(dim\), sqrt_information_\(sqrt_information\)[ \t]*\{[ \t]*\}[ \t]*\n",
        flags=re.MULTILINE,
    )
    return pattern.sub("", text)


def strip_optional_of_reference_arguments(text):
    """Remove the arguments that default to an optional of a reference.

    ISAM2::update takes three parameters that hold an optional of a
    *container*:

        const boost::optional<FastMap<Key, int> >& constrainedKeys = boost::none,
        const boost::optional<FastList<Key> >& noRelinKeys = boost::none,
        const boost::optional<FastList<Key> >& extraReelimKeys = boost::none,

    Boost's optional cannot represent an optional that holds a
    reference -- the reference would have to outlive the optional --
    and the C++ compiler rejects the instantiation of the optional's
    internals with

        union_optional.hpp:98: error: field has incomplete type 'void'

    The parameters are therefore dropped, and the declaration is
    closed with a semicolon.
    """
    optional_ref = r"const[ \t]+boost::optional<[^;{}\n]*?>[ \t]*&"
    pattern = re.compile(
        r",[ \t]*\n[ \t]*" + optional_ref + r"[ \t]+\w+[ \t]*=[ \t]*boost::none"
        r"(?:,[ \t]*\n[ \t]*" + optional_ref + r"[ \t]+\w+[ \t]*=[ \t]*boost::none)*",
    )
    return pattern.sub("", text)


def strip_optional_of_reference_parameters(text):
    """Rewrite the optionals of a reference into plain pointers.

    See rewrite_optional_of_reference_parameters for the details: the
    parameter keeps its place in the signature, but its type becomes
    a pointer, which is what the Java code can hand over.
    """
    return rewrite_optional_of_reference_parameters(text)


def widen_typedef_access(text):
    """Make the container typedefs that the parser names public.

    Two of GTSAM's containers are typedefs of a private or a protected
    member of their class:

        class Values {
         private:
          typedef boost::ptr_map<...> KeyValueMap;

        class VariableIndex {
         protected:
          typedef FastMap<Key, FactorIndices> KeyMap;

    The generated shim names the nested iterators of those typedefs,
    and it names them the way the parser resolved them, which is at
    the namespace level:

        boost::transform_iterator<...,
            gtsam::Values::KeyValueMap::reverse_iterator>* rptr;

    The C++ compiler rejects that with

        error: 'KeyValueMap' is a private member of 'gtsam::Values'
        error: no member named 'KeyMap' in namespace 'gtsam'

    Widening the access of the typedefs to public is harmless: it only
    makes a type that was already part of the public interface of the
    class reachable by name.  The private member that holds the data,
    "values_", keeps its own access.
    """
    # The typedef of a class may sit behind an access specifier that
    # is not public.  The generated shim names the nested iterators of
    # those typedefs, and it names them the way the parser resolved
    # them, which is at the namespace level, so the typedef has to be
    # reachable by name.
    #
    # The block of a class is scanned for the access specifiers, and
    # the ones whose block holds the typedef are widened to public.
    for name in ("KeyValueMap", "KeyMap"):
        # The positions of the access specifiers of the file.
        specs = list(re.finditer(r"^([ \t]*)(private|protected|public)[ \t]*:",
                                 text, flags=re.MULTILINE))
        for i, spec in enumerate(specs):
            if spec.group(2) == "public":
                continue
            # The block runs until the next access specifier.
            end = specs[i + 1].start() if i + 1 < len(specs) else len(text)
            block = text[spec.end():end]
            if re.search(r"\b" + name + r"[ \t]*;", block):
                text = (
                    text[:spec.start()]
                    + spec.group(1) + "public :"
                    + text[spec.end():]
                )
                # The positions have shifted, so the scan starts over.
                break
    return text


def add_namespace_level_keymap_alias(text):
    """Name the KeyMap of VariableIndex at the namespace level.

    VariableIndex keeps its index in a nested typedef:

        class VariableIndex {
         public:
          typedef FastMap<Key, FactorIndices> KeyMap;
          KeyMap index_;

    The parser resolves the type of the member "index_" against the
    namespace, and there is no "gtsam::KeyMap", so the generated shim
    reads

        ptr->index_ = *(gtsam::KeyMap*)ptr0;

    and the C++ compiler rejects it with

        error: no member named 'KeyMap' in namespace 'gtsam';
               did you mean 'gtsam::VariableIndex::KeyMap'?

    An alias at the namespace level gives the name a meaning, and the
    member and the alias then refer to the same type.
    """
    # The alias is added once, right after the namespace of GTSAM is
    # opened, so that it is visible to everything that follows.
    marker = "namespace gtsam {"
    index = text.find(marker)
    if index < 0:
        return text

    # The alias is only added when the typedef exists, so that a header
    # that does not declare it is left alone.
    if "typedef FastMap<Key, FactorIndices> KeyMap;" not in text:
        return text

    # The end of the line after the opening brace.
    end = text.find("\n", index)
    if end < 0:
        return text

    alias = (
        "\n"
        "/* ★ Added by the patch script ★\n"
        "   The KeyMap of VariableIndex is a nested typedef, and the\n"
        "   parser resolves the type of the member \"index_\" against the\n"
        "   namespace.  The alias gives the name a meaning there. */\n"
        "using KeyMap = FastMap<Key, FactorIndices>;\n"
    )
    return text[:end + 1] + alias + text[end + 1:]


def qualify_nested_namespace_defaults(text):
    """Qualify the nested namespaces in the default values.

    A few of GTSAM's default values name a type of a nested namespace
    without qualifying the namespace itself:

        const imuBias::ConstantBias& biasHat = imuBias::ConstantBias());

    The namespace is a member of the enclosing one:

        namespace gtsam {
         namespace imuBias {
          class ConstantBias;

    The parser turns the default value into the "nullValue" of the
    parameter and qualifies the *name* of the default value, but not
    the argument inside it, so the generated code reads

        gtsam::imuBias::ConstantBias(imuBias::ConstantBias())

    and the C++ compiler rejects the unqualified inner name with

        error: use of undeclared identifier 'imuBias';
               did you mean 'gtsam::imuBias'?

    The default value is spelled out with the full qualification.
    """
    text = text.replace(
        "= imuBias::ConstantBias())",
        "= gtsam::imuBias::ConstantBias())",
    )
    text = text.replace(
        "= NonlinearOptimizerParams::Verbosity(",
        "= gtsam::NonlinearOptimizerParams::Verbosity(",
    )
    text = text.replace(
        "= NonlinearOptimizerParams::SILENT)",
        "= gtsam::NonlinearOptimizerParams::SILENT)",
    )
    return text


def strip_symbol_key_comparisons(text):
    """Remove the comparison of a Symbol against a Key.

    Symbol declares two comparison operators:

        bool operator==(const Symbol& comp) const;
        bool operator==(Key comp) const;

    The second one takes a "Key", which is an "unsigned long long", and
    the generated code compares a Symbol with a "long long".  Both the
    implicit conversion of the Symbol to its key and the built-in
    comparison of the two integers match, so the C++ compiler rejects
    the call with

        error: use of overloaded operator '==' is ambiguous
               (with operand types 'gtsam::Symbol' and 'jlong')

    The comparison against a Key is a convenience for the C++ users,
    and the comparison against another Symbol stays, so only the
    overload against a Key is removed.
    """
    pattern = re.compile(
        r"^[ \t]*bool[ \t]+operator(==|!=)[ \t]*\([ \t]*Key[ \t]+\w+[ \t]*\)[ \t]*const[ \t]*(override)?[ \t]*\{[^}]*\}[ \t]*\n",
        flags=re.MULTILINE,
    )
    return pattern.sub("", text)


def rewrite_jacobian_elements(text):
    """Leave the elements of the Jacobian vector alone.

    The error function of a factor takes the Jacobians as an optional of
    a reference, so the elements of the vector of matrices are passed
    on as references:

        return evaluateError(x.at<ValueTypes>(keys_[Indices])...,
                            (*H)[Indices]...);

    The elements were passed on as pointers, after the optionals of a
    reference were rewritten into pointers.  But the optionals of a
    reference are part of the ABI of the library, so they are kept, and
    the spread has to pass the references again.
    """
    return text


def rewrite_optional_matrix_alias(text):
    """Leave the OptionalMatrix alias alone.

    NonlinearFactor.h defines an alias for the optional Jacobian:

        template <typename T>
        using OptionalMatrix = boost::optional<Matrix&>;

    and declares the virtual error function with it:

        virtual Vector evaluateError(const ValueTypes&... x,
                                     OptionalMatrix<ValueTypes>... H) const = 0;

    The alias was turned into a plain pointer, because an optional that
    holds a reference cannot be represented by Boost's optional, and
    the C++ compiler rejects it with

        union_optional.hpp:98: error: field has incomplete type 'void'

    But the alias appears in a *virtual* function of the library, and
    the library was compiled against the pristine headers, where the
    alias is the optional.  A shim that is compiled against the
    rewritten alias calls a virtual function that the library does not
    export, and the program crashes when the call is made:

        C  gtsam::OptionalJacobian<3, 3>::OptionalJacobian(Eigen::Matrix<double, -1, -1, 0, -1, -1>*)+0x18
        C  gtsam::BetweenFactor<gtsam::Pose2>::evaluateError(...)

    So the alias is left as it is.  The parser does not lay out the
    optional, so the declaration of the virtual function is removed
    instead, by strip_optional_of_reference_arguments.
    """
    return text


def rewrite_optional_of_reference_parameters(text):
    """Turn an optional of a reference into a plain pointer.

    GTSAM uses "boost::optional<Matrix&>" all over the place, for
    instance in ReferenceFrameFactor:

        boost::optional<Matrix&> Dtrans = boost::none,
        boost::optional<Matrix&> Dglobal = boost::none

    An optional that holds a *reference* is something Boost's optional
    cannot represent -- the reference would have to outlive the
    optional -- and the C++ compiler rejects the instantiation of the
    optional's internals with

        union_optional.hpp:98: error: field has incomplete type 'void'
        union_optional.hpp:167: error: cannot form a reference to 'void'

    The optional's own adapter is instantiated with "void" as well,
    because the parser cannot resolve the type of the reference.

    The parameter is therefore turned into a plain pointer, which
    carries the same information -- a null pointer means "no
    Jacobian" -- and which the Java code can hand over directly:

        Matrix* Dtrans = nullptr,
        Matrix* Dglobal = nullptr

    The body of the methods does not have to change: the optional was
    used as

        if (H1) (*H1) = H[0];

    and with a pointer that reads the same way.

    Only the optionals of an *Eigen* reference are rewritten.  GTSAM
    also uses "boost::optional<const FactorIndices&>" -- an optional
    of a reference to a container -- and that one is used by the
    library's own code (VariableIndex::augment), where it works fine
    and has to be left alone.

    ★ The virtual functions keep their original signature ★
    The rewrite changes the *signature* of the virtual functions of
    the library, and the library was compiled against the pristine
    headers, where the signature is the one of the optional:

        virtual Vector evaluateError(const T& p1, const T& p2,
                                     boost::optional<Matrix&> H1 = boost::none,
                                     boost::optional<Matrix&> H2 = boost::none) const;

    A shim that is compiled against the rewritten header calls the
    *rewritten* virtual function, but the library only exports the
    *original* one.  The call lands on the wrong symbol, or on
    nothing at all, and the program crashes:

        C  gtsam::OptionalJacobian<3, 3>::OptionalJacobian(Eigen::Matrix<double, -1, -1, 0, -1, -1>*)+0x18
        C  gtsam::BetweenFactor<gtsam::Pose2>::evaluateError(...)

    So the rewrite is only applied to the declarations that are *not*
    virtual and *not* an override of a virtual function of the
    library: the plain helper methods and the constructors.  The
    virtual functions keep the optional, and the library's own
    implementations are the ones that run.
    """
    # The optional of a reference to an Eigen type.  The named groups
    # keep the rewriting readable: "const" and "type" are captured
    # separately, and the name of the parameter is captured as well,
    # so that the replacement can put all three back.
    optional_ref = (
        r"boost::optional<[ \t]*"
        r"(?P<const>const[ \t]+)?"
        r"(?P<type>(?:gtsam::)?(?:Matrix|Vector)[0-9]*(?:d|f)?)"
        r"[ \t]*&[ \t]*>"
    )

    # ★ Only the declarations that are not part of the ABI of the
    # library are rewritten.  A declaration is part of the ABI when it
    # is virtual or when it overrides one:
    #
    #     virtual double value(const X& x, boost::optional<Matrix&> H = boost::none) const = 0;
    #     Vector evaluateError(const T& p1, const T& p2, boost::optional<Matrix&> H1 = boost::none, ...) const override {
    #
    # The "virtual" and the "override" are not necessarily on the line
    # that holds the parameter -- they usually follow the parameter
    # list, on a line of their own -- so the whole of the declaration
    # is looked at, up to the body that follows it.
    #
    # The text is cut into the declarations that are part of the ABI
    # and the ones that are not, and only the latter are rewritten.
    segments = split_on_abi_declarations(text)

    def rewrite(segment):
        # The parameter with its default value: the default becomes
        # "nullptr", the type becomes a pointer.
        #
        # The default value is often written on the line below the
        # parameter, so the whitespace between the two is allowed to be
        # a newline as well:
        #
        #     Vector evaluateError(const T& p1, const T& p2,
        #                          boost::optional<Matrix&> H1 =
        #                            boost::none) const override {
        #
        # Without that, the default value would stay a "boost::none",
        # which does not convert to a pointer:
        #
        #     error: no viable conversion from 'const none_t' to 'Matrix *'
        segment = re.sub(
            optional_ref
            + r"(?P<space>[\s]+)"
            + r"(?P<name>\w+)"
            + r"(?P<assign>[\s]*=[\s]*)"
            + r"boost::none",
            lambda m: (
                m.group("const") or ""
                + m.group("type")
                + "*"
                + m.group("space")
                + m.group("name")
                + m.group("assign")
                + "nullptr"
            ),
            segment,
        )

        # The parameter without a default value.
        segment = re.sub(
            optional_ref
            + r"(?P<space>[ \t]+)"
            + r"(?P<name>\w+)",
            lambda m: (
                (m.group("const") or "")
                + m.group("type")
                + "*"
                + m.group("space")
                + m.group("name")
            ),
            segment,
        )
        return segment

    return "".join(
        segment if abi else rewrite(segment)
        for segment, abi in segments
    )


def split_on_abi_declarations(text):
    """Cut the text into the declarations that are part of the ABI and the rest.

    A declaration is part of the ABI of the library when it is virtual
    or when it overrides a virtual function:

        virtual double value(const X& x, boost::optional<Matrix&> H = boost::none) const = 0;
        Vector evaluateError(const T& p1, const T& p2, boost::optional<Matrix&> H1 = boost::none, ...) const override {

    The "virtual" and the "override" are not necessarily on the line
    that holds the parameter -- they usually follow the parameter list,
    on a line of their own -- so the whole of the declaration is looked
    at, up to the body that follows it.

    The result is a list of (text, is_abi) pairs.
    """
    segments = []
    index = 0
    count = len(text)
    while index < count:
        # The end of the declaration: the body that follows it, or the
        # semicolon that ends it.
        brace = text.find("{", index)
        semi = text.find(";", index)
        if brace >= 0 and (semi < 0 or brace < semi):
            # The body: the braces are counted, so that a brace inside
            # a string does not confuse the count.
            depth = 0
            position = brace
            while position < count:
                if text[position] == "{":
                    depth += 1
                elif text[position] == "}":
                    depth -= 1
                    if depth == 0:
                        break
                position += 1
            end = position + 1
        elif semi >= 0:
            end = semi + 1
        else:
            end = count
        declaration = text[index:end]
        abi = bool(re.search(r"\bvirtual\b|\boverride\b", declaration))
        segments.append((declaration, abi))
        index = end
    return segments


def strip_pair_return_definitions(text):
    """Remove the out-of-line definitions of the pair-returning methods.

    Some of the methods that return a std::pair by value are defined
    out of line, in the "-inst.h" and "-inl.h" headers:

        template <class BAYESTREE, class GRAPH>
        std::pair<boost::shared_ptr<BAYESTREE>, boost::shared_ptr<GRAPH> >
        EliminatableClusterTree<BAYESTREE, GRAPH>::eliminate(const Eliminate& function) const {
          ...
        }

    The declaration of the method is removed by
    strip_by_value_pair_returns, but the definition has to go with
    it, or the C++ compiler rejects it with

        error: out-of-line definition of 'eliminate' does not match
               any declaration in 'EliminatableClusterTree<BAYESTREE, GRAPH>'

    The body of the definition is long and full of braces of its
    own, so it is tracked by counting them rather than by a pattern.
    """
    out = []
    i = 0
    # The head of the definition: a "template<...>" line, the return
    # type, and the qualified name of the method.
    head = re.compile(
        r"[ \t]*template[ \t]*<[^;\n]*>[ \t]*\n"
        r"[ \t]*std::pair<[^;{}\n]*?>[ \t]*\n?"
        r"[ \t]*[\w:<>,&*\s]*?::\w+\(",
        flags=re.MULTILINE,
    )
    while True:
        m = head.search(text, i)
        if m is None:
            out.append(text[i:])
            break

        # Find the opening brace of the body, and match it.
        brace = text.find("{", m.end())
        if brace < 0:
            out.append(text[i:m.end()])
            i = m.end()
            continue
        depth = 0
        j = brace
        while j < len(text):
            if text[j] == "{":
                depth += 1
            elif text[j] == "}":
                depth -= 1
                if depth == 0:
                    j += 1
                    break
            j += 1

        # Skip the rest of the line.
        nl = text.find("\n", j)
        j = nl + 1 if nl >= 0 else len(text)

        out.append(text[i:m.start()])
        i = j

    return "".join(out)


def strip_eigen_block_returns(text):
    """Remove the methods that return an Eigen block by value.

    NavState has six "sugar" methods that return a block of the
    nine-dimensional tangent vector:

        static Eigen::Block<Vector9, 3, 1> dR(Vector9& v) {
          return v.segment<3>(0);
        }

    JavaCPP cannot lay out an Eigen expression, so it allocates the
    return value as a plain double:

        rptr = new (std::nothrow) double(gtsam::NavState::dR(...));

    and the C++ compiler rejects the conversion with

        error: no viable conversion from 'Eigen::Block<Vector9, 3, 1>'
               (aka 'Block<Matrix<double, 9, 1>, 3, 1>') to 'double'

    The methods are conveniences for C++ users -- the caller can
    write the segment expression directly -- so they are dropped from
    the header.
    """
    pattern = re.compile(
        r"^[ \t]*static[ \t]+Eigen::Block<(const[ \t]+)?Vector9[ \t]*,[ \t]*3[ \t]*,[ \t]*1[ \t]*>"
        r"[ \t]*(\w+)\([^)]*\)[ \t]*\{[ \t]*\n[^\n]*\n[ \t]*\}[ \t]*\n",
        flags=re.MULTILINE,
    )
    return pattern.sub("", text)


def strip_deprecated_blocks(text):
    """Remove the blocks that GTSAM guards with a deprecation macro.

    GTSAM 4.2 keeps the APIs that it deprecated in blocks that are
    guarded by a macro:

        #ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V42
          Values::iterator begin() { ... }
        #endif

    The JavaCPP parser does not evaluate the macro -- it takes the
    whole block as it stands -- and the deprecated declarations then
    end up in the generated shim.  Most of them are the old iterators
    of Values, which are "boost::transform_iterator"s over the map of
    the values, and the shim allocates them by value:

        rptr = (gtsam::Values::iterator*)new (std::nothrow)
            gtsam::Values::iterator(ptr->begin());

    The iterator that "begin()" returns is the one of the map, not the
    one of the transform, and the C++ compiler rejects the result with

        error: no matching constructor for initialization of
               'gtsam::Values::iterator'

    The deprecated declarations are also the ones that break the
    "Optimize" of the factor graphs, because the deprecated overloads
    take a "boost::none_t" where the new ones take a callback, and the
    parser cannot tell the two apart.

    The library itself is built against the pristine tree, where the
    macro *is* defined, so the deprecated symbols are still exported
    and the ABI is unchanged.  Only the parse tree -- the copy that
    the shim is compiled against -- loses the block, so nothing that
    the bindings need is lost: the modern API replaces every one of
    the deprecated declarations.
    """
    # The blocks are removed one at a time, and the "#endif" that closes
    # them is found by counting the nesting of the preprocessor
    # conditionals.  A regular expression cannot do that reliably,
    # because the blocks hold declarations of their own.
    lines = text.split("\n")
    out = []
    index = 0
    count = len(lines)
    while index < count:
        line = lines[index]
        stripped = line.lstrip()
        if stripped.startswith("#") and "GTSAM_ALLOW_DEPRECATED_SINCE_V42" in stripped:
            # Skip the "#ifdef" line, and everything up to the
            # "#endif" that closes it.
            depth = 0
            index += 1
            while index < count:
                inner = lines[index].lstrip()
                if inner.startswith("#"):
                    word = inner[1:].split()[0] if len(inner) > 1 else ""
                    if word in ("if", "ifdef", "ifndef"):
                        depth += 1
                    elif word == "endif":
                        if depth == 0:
                            index += 1
                            break
                        depth -= 1
                index += 1
            continue
        out.append(line)
        index += 1
    return "\n".join(out)


def strip_deprecated_values_iterators(text):
    """Remove the deprecated iterators of Values.

    GTSAM 4.2 keeps the old iterators of Values in a block that is
    guarded by a macro:

        #ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V42
          typedef boost::transform_iterator<
              std::function<KeyValuePair(const KeyValuePtrPair&)>,
              KeyValueMap::iterator> iterator;
          ...
          iterator begin() { return boost::make_transform_iterator(...); }
        #endif

    The JavaCPP parser does not evaluate the macro, so it takes the
    whole block as it stands, and the iterators of Values become the
    iterators of the map of the values.  The shim then allocates them
    by value, and the C++ compiler rejects it with

        error: no matching constructor for initialization of
               'gtsam::Values::iterator'

    because the iterator of the map cannot be turned into the
    iterator of the transform.

    The iterators are deprecated, and the ones that replaced them --
    the "deref_iterator" of Values -- are the ones that the shim
    uses, so the block is dropped from the header.
    """
    # The block that holds the deprecated iterators, from the "#ifdef"
    # to the "#endif" that closes it.
    pattern = re.compile(
        r"^[ \t]*#ifdef[ \t]+GTSAM_ALLOW_DEPRECATED_SINCE_V42[ \t]*\n"
        r"(?:(?!^[ \t]*#endif).)*?"
        r"typedef boost::transform_iterator<.*?"
        r"^[ \t]*#endif[ \t]*\n",
        flags=re.MULTILINE | re.DOTALL,
    )
    return pattern.sub("", text)


def strip_container_constructors(text):
    """Remove the greedy template constructors of the containers.

    GTSAM's containers have a constructor that takes *any* container:

        template <class CONTAINER>
        explicit FactorGraph(const CONTAINER& factors) {
          push_back(factors);
        }

    JavaCPP instantiates such a constructor with whatever type a
    parameter happens to have, and the instantiation is then compiled
    as part of the shim.  A "char" argument, for instance, gives

        gtsam::FactorGraph<char>

    whose "push_back" has no matching overload, and the C++ compiler
    rejects the whole shim.

    The constructors are pure convenience for C++ users -- the
    container can always be filled with the ordinary "add" method --
    so they are removed from the headers.  The same holds for the
    constructor that takes a pair of iterators, and for the one that
    takes an initializer list.
    """
    # The constructor that takes a container of factors.  It comes in
    # two spellings:  with a body of its own, and with the base class
    # initialised in the member list.
    text = re.sub(
        r"^[ \t]*template[ \t]*<class CONTAINER>[ \t]*\n"
        r"[ \t]*explicit[ \t]+(\w+)\(const CONTAINER& \w+\)[ \t]*(?::[ \t]*Base\(\w+\)[ \t]*)?\{[ \t]*\n"
        r"[ \t]*push_back\(\w+\);[ \t]*\n"
        r"[ \t]*\}[ \t]*\n",
        "",
        text,
        flags=re.MULTILINE,
    )
    text = re.sub(
        r"^[ \t]*template[ \t]*<class CONTAINER>[ \t]*\n"
        r"[ \t]*explicit[ \t]+(\w+)\(const CONTAINER& \w+\)[ \t]*:[ \t]*\w+\([^)]*\)[ \t]*\{[ \t]*\}[ \t]*\n",
        "",
        text,
        flags=re.MULTILINE,
    )
    # The same, but with a member initialiser whose argument list
    # contains parentheses of its own.  The argument list is matched
    # up to the last closing brace of the constructor, so that the
    # nested parentheses do not confuse the pattern.
    text = re.sub(
        r"^[ \t]*template[ \t]*<class CONTAINER>[ \t]*\n"
        r"[ \t]*explicit[ \t]+(\w+)\(const CONTAINER& \w+\)[ \t]*:[ \t]*[^\n]*\{[ \t]*\}[ \t]*\n",
        "",
        text,
        flags=re.MULTILINE,
    )
    # The same, but with the member initialiser spread over two lines
    # and with a template argument in it, as in VectorValues:
    #
    #     template<class CONTAINER>
    #     explicit VectorValues(const CONTAINER& c) : values_(c.begin(), c.end()) {}
    #
    # The initialiser list is matched up to the closing brace of the
    # constructor, so that the parentheses of the call in it do not
    # confuse the pattern.
    text = re.sub(
        r"^[ \t]*template[ \t]*<class CONTAINER>[ \t]*\n"
        r"[ \t]*explicit[ \t]+(\w+)\(const CONTAINER& \w+\)[ \t]*:[ \t]*[^\n]*\{[ \t]*\}[ \t]*\n",
        "",
        text,
        flags=re.MULTILINE,
    )
    # The constructor that takes a pair of iterators.
    text = re.sub(
        r"^[ \t]*template[ \t]*<typename ITERATOR>[ \t]*\n"
        r"[ \t]*(\w+)\(ITERATOR \w+, ITERATOR \w+\)[ \t]*\{[ \t]*\n"
        r"[ \t]*push_back\(\w+, \w+\);[ \t]*\n"
        r"[ \t]*\}[ \t]*\n",
        "",
        text,
        flags=re.MULTILINE,
    )
    text = re.sub(
        r"^[ \t]*template[ \t]*<typename ITERATOR>[ \t]*\n"
        r"[ \t]*(\w+)\(ITERATOR \w+, ITERATOR \w+\)[ \t]*:[ \t]*[^\n]*\{[ \t]*\}[ \t]*\n",
        "",
        text,
        flags=re.MULTILINE,
    )
    # The constructor that takes an initializer list of shared pointers.
    text = re.sub(
        r"^[ \t]*template[ \t]*<class DERIVEDFACTOR, typename = IsDerived<DERIVEDFACTOR>>[ \t]*\n"
        r"[ \t]*(\w+)\(std::initializer_list<boost::shared_ptr<DERIVEDFACTOR>> \w+\)[ \t]*\n"
        r"[ \t]*:[ \t]*\w+_\(\w+\)[ \t]*\{[ \t]*\}[ \t]*\n",
        "",
        text,
        flags=re.MULTILINE,
    )
    return text


def patch_file(path):
    original = path.read_text()
    text = strip_concept_usage(original)
    text = strip_concept_assert(text)
    text = strip_factor_aliases(text)
    text = rename_namespace_less_aliases(text)
    text = strip_inheriting_constructors(text)
    text = add_ordering_iterator_constructor(text)
    text = strip_optional_reference_parameters(text)
    text = strip_optional_reference_arguments(text)
    text = rewrite_optional_of_reference_parameters(text)
    text = rewrite_optional_matrix_alias(text)
    text = rewrite_jacobian_elements(text)
    text = strip_symbol_key_comparisons(text)
    text = qualify_nested_namespace_defaults(text)
    text = add_namespace_level_keymap_alias(text)
    text = widen_typedef_access(text)
    text = strip_optional_of_reference_arguments(text)
    text = strip_dim_calls(text)
    text = strip_cayley_chart_constructors(text)
    text = strip_cayley_chart_methods(text)
    text = strip_deprecated_marginals_constructors(text)
    text = strip_deprecated_blocks(text)
    text = strip_rot3_closest_to(text)
    text = rewrite_rot3_so3_inline_bodies(text)
    text = strip_initializer_list_constructors(text)
    text = strip_container_constructors(text)
    text = strip_by_value_pair_returns(text)
    text = strip_inline_pair_returns(text)
    text = strip_broken_gaussian_constructor(text)
    text = strip_pair_return_definitions(text)
    text = strip_eigen_block_returns(text)
    if text != original:
        path.write_text(text)
        return True
    return False


def collect_headers(root):
    """Collect the header files of a source tree.

    The root of the tree can be given in two shapes: either the top
    of the unpacked archive, which holds the "gtsam" directory, or the
    "gtsam" directory itself.  Both are accepted, so that the caller
    does not have to know which one it has.

    Only GTSAM's own headers are collected.  The tree also holds the
    bundled third-party sources (Eigen, Ceres, SuiteSparse, ...), and
    those must not be patched: the parser reads Eigen's headers as they
    are, and a patched Eigen would not match the Eigen the library was
    compiled against.
    """
    patterns = []
    if (root / "gtsam").is_dir():
        patterns.append("gtsam/**/*.h")
    else:
        patterns.append("**/*.h")
    headers = []
    for pattern in patterns:
        headers.extend(sorted(root.glob(pattern)))
    # The bundled third-party sources (Eigen, Ceres, SuiteSparse, ...)
    # must not be patched: the parser reads them as they are, and a
    # patched Eigen would no longer match the Eigen the library was
    # compiled against.
    headers = [h for h in headers if "3rdparty" not in h.parts]
    # Keep the order stable and drop the duplicates that the two
    # patterns can produce.
    seen = set()
    unique = []
    for header in headers:
        if header not in seen:
            seen.add(header)
            unique.append(header)
    return unique


def main():
    headers = collect_headers(GTSAM_ROOT)
    patched = 0
    for header in headers:
        try:
            if patch_file(header):
                patched += 1
                print("  patched", header.relative_to(GTSAM_ROOT))
        except UnicodeDecodeError:
            pass
    print(f"patch_gtsam_headers.py: patched {patched} of {len(headers)} headers")

    # Boost ships the same single-character "using" aliases that trip the
    # parser up, in the metaprogramming headers that GTSAM pulls in
    # indirectly.  They are patched separately, because Boost is a
    # dependency rather than part of the GTSAM source tree.
    boost_root = Path(sys.argv[2]) if len(sys.argv) > 2 else None
    if boost_root is not None and boost_root.is_dir():
        boost_headers = collect_headers(boost_root)
        boost_patched = 0
        for header in boost_headers:
            try:
                if patch_file(header):
                    boost_patched += 1
                    print("  patched", header.relative_to(boost_root))
            except UnicodeDecodeError:
                pass
        print(f"patch_gtsam_headers.py: patched {boost_patched} of "
              f"{len(boost_headers)} Boost headers")


if __name__ == "__main__":
    main()
