// GLES 3.0 entry point: core headers, extension enums, context-generation tracking and optional error checks.
#pragma once
#include <GLES3/gl3.h>
#include <GLES2/gl2ext.h>

#include <cstdint>

namespace trike::gl {

// Object names belong to one context. The generation is bumped whenever a context is destroyed or lost; wrappers
// created under an older generation forget their names instead of deleting objects of the new context.
uint32_t contextGeneration();
void notifyContextLost();

// glGetError is a pipeline sync on some drivers: off by default, on in tests.
void setErrorChecks(bool on);
bool errorChecks();
// Drains the GL error queue; returns false (and prints) if checks are on and an error was pending.
bool check(const char* where);

}  // namespace trike::gl
