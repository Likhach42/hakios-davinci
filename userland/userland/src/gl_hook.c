/* libhakios-gl-hook.dylib: dyld interposers for the OpenGL ES functions of OpenGLES.framework,
 * so that a program calling gl* directly reaches the Mesa context behind EAGLContext (src/eagl.c).
 * gl_hook_gen.h is made by mkglhook.py. */
#include "gl_hook_gen.h"
