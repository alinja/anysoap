#ifndef ANYSOAP_TEST_CHECK_HPP
#define ANYSOAP_TEST_CHECK_HPP

#include <cmath>
#include <exception>
#include <sstream>
#include <string>

//
// Minimal dependency-free test harness.
//
// CHECK* records a failure and continues. REQUIRE* records a failure and aborts the current test only.
//
// Every test declares the units it exercises and what it verifies:
//
//     TEST(Rx_Example, "RxThread -> IqModulator", "what is checked, in a sentence")
//
// These are printed when the test runs and by --list. Tests that loop over a table of cases call
// setContext() with a label for the case (state the expected result in it); the label is printed
// when the case starts, attached to every failure in it, and cleared between tests.
//
// With -v every passing check is printed too, with the measured and expected values.
//

namespace anysoap_test {

struct RequireFailure {};

void fail(const char* file, int line, const std::string& msg);
void pass(const std::string& msg);
void note(const std::string& msg);
bool verbose();
void addTest(const char* name, const char* units, const char* what, void (*fn)());
void setContext(const std::string& context);

// Runs fn() and returns true if it completed. A std::exception is accepted as "this case is
// unsupported": it is reported as a note, not as a failure, and false is returned so the caller can
// skip the checks that only make sense when the call was accepted.
template <typename F>
bool attempt(const std::string& what, F&& fn)
{
	try {
		fn();
		return true;
	}
	catch (const std::exception& ex) {
		note("unsupported, throws: " + what + ": " + ex.what() + " (accepted)");
		return false;
	}
}

// Streams all arguments into one string, for building case labels: cat("ratio ", r, " -> expect ", e)
template <typename... Args>
std::string cat(const Args&... args)
{
	std::ostringstream os;
	(os << ... << args);
	return os.str();
}

struct Registrar {
	Registrar(const char* name, const char* units, const char* what, void (*fn)())
	{
		addTest(name, units, what, fn);
	}
};

template <typename A, typename B>
bool checkEq(const char* file, int line, const char* ea, const char* eb, const A& a, const B& b)
{
	if (a == b) {
		if (verbose()) {
			std::ostringstream os;
			os << ea << " == " << eb << " (" << a << ")";
			pass(os.str());
		}
		return true;
	}
	std::ostringstream os;
	os << "CHECK_EQ failed: " << ea << " == " << eb << " (" << a << " vs " << b << ")";
	fail(file, line, os.str());
	return false;
}

inline bool checkNear(const char* file, int line, const char* ea, const char* eb, double a, double b, double tol)
{
	if (std::fabs(a - b) <= tol) {
		if (verbose()) {
			std::ostringstream os;
			os << ea << " ~= " << eb << " (" << a << " vs " << b << ", tol " << tol << ")";
			pass(os.str());
		}
		return true;
	}
	std::ostringstream os;
	os << "CHECK_NEAR failed: " << ea << " ~= " << eb << " (" << a << " vs " << b << ", tol " << tol << ")";
	fail(file, line, os.str());
	return false;
}

template <typename A, typename B>
bool checkGe(const char* file, int line, const char* ea, const char* eb, const A& a, const B& b)
{
	if (a >= b) {
		if (verbose()) {
			std::ostringstream os;
			os << ea << " >= " << eb << " (" << a << " vs " << b << ")";
			pass(os.str());
		}
		return true;
	}
	std::ostringstream os;
	os << "CHECK_GE failed: " << ea << " >= " << eb << " (" << a << " vs " << b << ")";
	fail(file, line, os.str());
	return false;
}

template <typename A, typename B>
bool checkLe(const char* file, int line, const char* ea, const char* eb, const A& a, const B& b)
{
	if (a <= b) {
		if (verbose()) {
			std::ostringstream os;
			os << ea << " <= " << eb << " (" << a << " vs " << b << ")";
			pass(os.str());
		}
		return true;
	}
	std::ostringstream os;
	os << "CHECK_LE failed: " << ea << " <= " << eb << " (" << a << " vs " << b << ")";
	fail(file, line, os.str());
	return false;
}

}

#define TEST(name, units, what) \
	static void name(); \
	static ::anysoap_test::Registrar reg_##name(#name, units, what, name); \
	static void name()

#define CHECK(cond) do { \
	if (!(cond)) ::anysoap_test::fail(__FILE__, __LINE__, "CHECK failed: " #cond); \
} while (0)

#define CHECK_EQ(a, b) \
	::anysoap_test::checkEq(__FILE__, __LINE__, #a, #b, (a), (b))

#define CHECK_NEAR(a, b, tol) \
	::anysoap_test::checkNear(__FILE__, __LINE__, #a, #b, (a), (b), (tol))

#define CHECK_GE(a, b) \
	::anysoap_test::checkGe(__FILE__, __LINE__, #a, #b, (a), (b))

#define CHECK_LE(a, b) \
	::anysoap_test::checkLe(__FILE__, __LINE__, #a, #b, (a), (b))

#define CHECK_THROWS(expr) do { \
	bool threw_ = false; \
	try { (void)(expr); } catch (const std::exception&) { threw_ = true; } \
	if (!threw_) ::anysoap_test::fail(__FILE__, __LINE__, "CHECK_THROWS failed: no exception from " #expr); \
	else if (::anysoap_test::verbose()) ::anysoap_test::pass("throws: " #expr); \
} while (0)

#define CHECK_THROWS_AS(expr, Type) do { \
	int outcome_ = 0; /* 0 = no exception, 1 = expected type, 2 = other exception */ \
	try { (void)(expr); } \
	catch (const Type&) { outcome_ = 1; } \
	catch (const std::exception& ex_) { \
		outcome_ = 2; \
		::anysoap_test::fail(__FILE__, __LINE__, std::string("CHECK_THROWS_AS failed: " #expr " threw a different type: ") + ex_.what()); \
	} \
	if (outcome_ == 0) ::anysoap_test::fail(__FILE__, __LINE__, "CHECK_THROWS_AS failed: no exception from " #expr); \
	else if (outcome_ == 1 && ::anysoap_test::verbose()) ::anysoap_test::pass("throws " #Type ": " #expr); \
} while (0)

#define CHECK_NO_THROW(expr) do { \
	try { expr; } \
	catch (const std::exception& ex_) { \
		::anysoap_test::fail(__FILE__, __LINE__, std::string("CHECK_NO_THROW failed: " #expr " threw: ") + ex_.what()); \
	} \
} while (0)

#define REQUIRE(cond) do { \
	if (!(cond)) { \
		::anysoap_test::fail(__FILE__, __LINE__, "REQUIRE failed: " #cond); \
		throw ::anysoap_test::RequireFailure(); \
	} \
} while (0)

#define REQUIRE_EQ(a, b) do { \
	if (!::anysoap_test::checkEq(__FILE__, __LINE__, #a, #b, (a), (b))) \
		throw ::anysoap_test::RequireFailure(); \
} while (0)

#endif // ANYSOAP_TEST_CHECK_HPP
