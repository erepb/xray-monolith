#pragma once

#include "sgi_format.h"

namespace sgi
{
	// Validation only: the trees file r__sgi_compare writes with the tree shade taken from the reference bake.
	static const char* const ORACLE_TREES_FILE = "level_trees_oracle.sgi";
}

namespace sgi_internal
{
	// r__sgi_compare indoor: the indoor records of a scene baked with every record passing the trees (bare) against
	// the reference's, as they are and under tree shade factors by cell; split gives the records' class and today's
	// light. at: only the 1 m cells around that point, by the hour; hour (not -1): the grid's entries of that hour.
	void compare_indoor(const sgi::Data& split, const sgi::Data& ref, const sgi::Data& bare, const Fvector* at,
	                    int hour);
}
