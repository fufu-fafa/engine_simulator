#pragma once
#include <SDL3/SDL.h>
#include <string>

namespace app {

// Creates a window with an OpenGL 4.1 core context. hidden = off-screen use by the screenshot tool.
inline SDL_Window* openWindow(const char* title, int w, int h, bool hidden, SDL_GLContext& ctx, std::string& err) {
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 4);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 1);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, SDL_GL_CONTEXT_FORWARD_COMPATIBLE_FLAG);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 0);
    SDL_Window* win = SDL_CreateWindow(title, w, h, SDL_WINDOW_OPENGL | SDL_WINDOW_HIGH_PIXEL_DENSITY | (hidden ? SDL_WINDOW_HIDDEN : SDL_WINDOW_RESIZABLE));
    if (!win) { err = SDL_GetError(); return nullptr; }
    ctx = SDL_GL_CreateContext(win);
    if (!ctx) { err = SDL_GetError(); return nullptr; }
    SDL_GL_MakeCurrent(win, ctx);
    return win;
}

}  // namespace app
