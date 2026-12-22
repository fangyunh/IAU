// scen.cpp: the scenario registry (plan Task 18). Each scen_*.cpp registers its own table at start-up (ScenReg in scen.h), so a new
// scenario file needs no edit here; build.sh compiles every scen*.cpp and rtl/iau/sim/scen.list names the expected set.
#include "scen.h"

#include <cstring>

namespace iau2 {

static std::vector<const Scen *> &registry()
{
	static std::vector<const Scen *> v;  // function-local: safe against static initialisation order across files
	return v;
}

void register_scens(const Scen *t, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		registry().push_back(&t[i]);
	}
}

const Scen *find_scen(const char *name)
{
	for (const Scen *s : registry()) {
		if (!strcmp(s->name, name)) {
			return s;
		}
	}
	return nullptr;
}

std::vector<const Scen *> all_scens() { return registry(); }

}  // namespace iau2
