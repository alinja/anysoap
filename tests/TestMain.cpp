#include <fnmatch.h>
#include <signal.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <iostream>
#include <string>
#include <vector>

#include "support/Check.hpp"

namespace anysoap_test {

struct TestCase {
	const char* name;
	const char* units;
	const char* what;
	void (*fn)();
};

// Function-local static: Registrar objects construct during static initialization in several TUs
static std::vector<TestCase>& registry()
{
	static std::vector<TestCase> tests;
	return tests;
}

static int g_test_failures = 0;
static std::string g_context;
static bool g_verbose = false;

void addTest(const char* name, const char* units, const char* what, void (*fn)())
{
	registry().push_back(TestCase{name, units, what, fn});
}

bool verbose()
{
	return g_verbose;
}

void setContext(const std::string& context)
{
	g_context = context;
	if (!context.empty()) {
		std::cout << "    case: " << context << std::endl;
	}
}

void pass(const std::string& msg)
{
	std::cout << "      ok  " << msg << std::endl;
}

void note(const std::string& msg)
{
	std::cout << "      note  " << msg << std::endl;
}

void fail(const char* file, int line, const std::string& msg)
{
	g_test_failures++;
	// One write for the whole line, so a crash on another thread cannot leave half a line behind
	std::string text = "  " + std::string(file) + ":" + std::to_string(line) + ": " + msg;
	if (!g_context.empty()) {
		text += " [" + g_context + "]";
	}
	text += "\n";
	std::cerr << text << std::flush;
}

}

// Prints "    <label> <text>", wrapping text at word boundaries so continuation lines align under it
static void printWrapped(const char* label, const char* text)
{
	const size_t width = 100;
	const std::string prefix = std::string("    ") + label + " ";
	const std::string indent(prefix.size(), ' ');

	std::string line = prefix;
	bool line_has_word = false;
	const std::string t(text);
	size_t pos = 0;
	while (pos < t.size()) {
		size_t end = t.find(' ', pos);
		if (end == std::string::npos) {
			end = t.size();
		}
		const std::string word = t.substr(pos, end - pos);
		if (line_has_word && line.size() + 1 + word.size() > width) {
			std::cout << line << "\n";
			line = indent;
			line_has_word = false;
		}
		if (line_has_word) {
			line += " ";
		}
		line += word;
		line_has_word = true;
		pos = end + 1;
	}
	std::cout << line << std::endl;
}

static void usage(const char* prog)
{
	std::cout << "Usage: " << prog << " [options] [test-name-or-pattern ...]\n"
		<< "  -v, --verbose   also print every passing check with measured and expected values\n"
		<< "  --list          list tests with the units they exercise and what they verify\n"
		<< "  --no-fork       run tests in this process (for debuggers); a crash or hang then ends the run\n"
		<< "  --timeout SEC   per-test time limit when forking, default 20\n"
		<< "  patterns        exact test names or fnmatch patterns, e.g. \"Rx_*\"; default is all tests\n"
		<< "\n"
		<< "By default every test runs in its own child process, so a crash, abort or hang is reported\n"
		<< "as that test's result instead of ending the whole run.\n";
}

// Runs one test body in the current process and returns its number of failed checks
static int runBody(const anysoap_test::TestCase& t)
{
	anysoap_test::g_test_failures = 0;
	anysoap_test::g_context.clear();
	try {
		t.fn();
	}
	catch (const anysoap_test::RequireFailure&) {
		// already reported by fail()
	}
	catch (const std::exception& ex) {
		anysoap_test::fail("(exception)", 0, std::string("unexpected exception: ") + ex.what());
	}
	catch (...) {
		anysoap_test::fail("(exception)", 0, "unexpected unknown exception");
	}
	return anysoap_test::g_test_failures;
}

enum class Outcome { Ok, Fail, Crash, Hang };

// Runs a test in a forked child. The parent never runs tests itself, so it stays single-threaded
// and fork() is safe. Returns the outcome; signal is set for Crash.
static Outcome runForked(const anysoap_test::TestCase& t, int timeout_s, int& signal)
{
	std::cout.flush();
	std::cerr.flush();

	const pid_t pid = fork();
	if (pid < 0) {
		std::perror("fork");
		return Outcome::Fail;
	}

	if (pid == 0) {
		// A deliberate crash should not leave core files behind
		struct rlimit no_core = {0, 0};
		setrlimit(RLIMIT_CORE, &no_core);

		const int failures = runBody(t);
		std::cout.flush();
		std::cerr.flush();
		std::exit(failures == 0 ? 0 : 1);
	}

	const auto start = std::chrono::steady_clock::now();
	int status = 0;
	for (;;) {
		const pid_t r = waitpid(pid, &status, WNOHANG);
		if (r == pid) {
			break;
		}
		if (r < 0) {
			std::perror("waitpid");
			return Outcome::Fail;
		}
		if (std::chrono::steady_clock::now() - start > std::chrono::seconds(timeout_s)) {
			kill(pid, SIGKILL);
			waitpid(pid, &status, 0);
			return Outcome::Hang;
		}
		usleep(2000);
	}

	if (WIFSIGNALED(status)) {
		signal = WTERMSIG(status);
		return Outcome::Crash;
	}
	return WEXITSTATUS(status) == 0 ? Outcome::Ok : Outcome::Fail;
}

int main(int argc, char *argv[])
{
	// Keep tests independent of whatever SoapySDR driver modules are installed on the machine.
	// Must be set before the first SoapySDR::Device::make() call.
	setenv("SOAPY_SDR_ROOT", "/nonexistent", 1);
	setenv("SOAPY_SDR_PLUGIN_PATH", "", 1);

	const auto& tests = anysoap_test::registry();

	bool list = false;
	bool fork_tests = true;
	int timeout_s = 20;
	std::vector<const char*> patterns;
	for (int i = 1; i < argc; i++) {
		if (std::strcmp(argv[i], "-v") == 0 || std::strcmp(argv[i], "--verbose") == 0) {
			anysoap_test::g_verbose = true;
		} else if (std::strcmp(argv[i], "--list") == 0) {
			list = true;
		} else if (std::strcmp(argv[i], "--no-fork") == 0) {
			fork_tests = false;
		} else if (std::strcmp(argv[i], "--timeout") == 0 && i + 1 < argc) {
			timeout_s = std::atoi(argv[++i]);
		} else if (std::strcmp(argv[i], "-h") == 0 || std::strcmp(argv[i], "--help") == 0) {
			usage(argv[0]);
			return EXIT_SUCCESS;
		} else {
			patterns.push_back(argv[i]);
		}
	}

	// Patterns are test names or fnmatch patterns such as "Rx_*"
	auto selected = [&](const anysoap_test::TestCase& t) {
		if (patterns.empty()) {
			return true;
		}
		for (const char* p : patterns) {
			if (fnmatch(p, t.name, 0) == 0) {
				return true;
			}
		}
		return false;
	};

	if (list) {
		for (const auto& t : tests) {
			if (selected(t)) {
				std::cout << t.name << "\n";
				printWrapped("units:", t.units);
				printWrapped("tests:", t.what);
			}
		}
		return EXIT_SUCCESS;
	}

	size_t ran = 0;
	size_t failed = 0;
	for (const auto& t : tests) {
		if (!selected(t)) {
			continue;
		}

		ran++;
		std::cout << "[ RUN  ] " << t.name << "\n";
		printWrapped("units:", t.units);
		printWrapped("tests:", t.what);

		Outcome outcome;
		int sig = 0;
		if (fork_tests) {
			outcome = runForked(t, timeout_s, sig);
		} else {
			outcome = runBody(t) == 0 ? Outcome::Ok : Outcome::Fail;
		}

		switch (outcome) {
		case Outcome::Ok:
			std::cout << "[  OK  ] " << t.name << std::endl;
			break;
		case Outcome::Fail:
			std::cout << "[ FAIL ] " << t.name << std::endl;
			failed++;
			break;
		case Outcome::Crash:
			std::cout << "[ CRASH ] " << t.name << " (signal " << sig << ": " << strsignal(sig) << ")" << std::endl;
			failed++;
			break;
		case Outcome::Hang:
			std::cout << "[ HANG ] " << t.name << " (no result after " << timeout_s << " s, killed)" << std::endl;
			failed++;
			break;
		}
	}

	if (ran == 0) {
		std::cerr << "No tests matched" << std::endl;
		return EXIT_FAILURE;
	}

	std::cout << ran - failed << "/" << ran << " tests passed" << std::endl;
	return failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
