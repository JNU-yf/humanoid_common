/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file offscreen_context.h
 * @brief 仿真相机渲染线程使用的 EGL 离屏上下文
 */

#ifndef OFFSCREEN_CONTEXT_H
#define OFFSCREEN_CONTEXT_H

#include <EGL/egl.h>
#include <EGL/eglext.h>

#include <stdexcept>

namespace perception {

// Offscreen desktop-GL context owned by the rendering thread.
class OffscreenContext {
public:
    OffscreenContext() = default;
    OffscreenContext(const OffscreenContext &) = delete;
    OffscreenContext &operator=(const OffscreenContext &) = delete;

    void Create(int width, int height) {
        constexpr EGLenum kSurfaceless = 0x31DD;  // EGL_PLATFORM_SURFACELESS_MESA
        const auto get_platform_display = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(
            eglGetProcAddress("eglGetPlatformDisplayEXT"));
        display_ = get_platform_display
            ? get_platform_display(kSurfaceless, EGL_DEFAULT_DISPLAY, nullptr)
            : eglGetDisplay(EGL_DEFAULT_DISPLAY);
        if (display_ == EGL_NO_DISPLAY || !eglInitialize(display_, nullptr, nullptr) ||
            !eglBindAPI(EGL_OPENGL_API)) {
            throw std::runtime_error("EGL OpenGL initialization failed");
        }
        const EGLint attributes[] = {
            EGL_SURFACE_TYPE, EGL_PBUFFER_BIT,
            EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT,
            EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8,
            EGL_DEPTH_SIZE, 24,
            EGL_NONE};
        EGLConfig config;
        EGLint count = 0;
        if (!eglChooseConfig(display_, attributes, &config, 1, &count) || count == 0) {
            throw std::runtime_error("no EGL config for offscreen OpenGL rendering");
        }
        const EGLint surface_attributes[] = {EGL_WIDTH, width, EGL_HEIGHT, height, EGL_NONE};
        surface_ = eglCreatePbufferSurface(display_, config, surface_attributes);
        context_ = eglCreateContext(display_, config, EGL_NO_CONTEXT, nullptr);
        if (surface_ == EGL_NO_SURFACE || context_ == EGL_NO_CONTEXT ||
            !eglMakeCurrent(display_, surface_, surface_, context_)) {
            throw std::runtime_error("cannot create an offscreen OpenGL context");
        }
    }

    // Largest framebuffer side of the current context, or 0 when it cannot be queried.
    int MaxRenderbufferSize() const {
        constexpr unsigned int kMaxRenderbufferSize = 0x84E8;  // GL_MAX_RENDERBUFFER_SIZE
        const auto get_integer = reinterpret_cast<void (*)(unsigned int, int *)>(
            eglGetProcAddress("glGetIntegerv"));
        int size = 0;
        if (get_integer) get_integer(kMaxRenderbufferSize, &size);
        return size;
    }

    ~OffscreenContext() {
        if (display_ == EGL_NO_DISPLAY) return;
        eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (context_ != EGL_NO_CONTEXT) eglDestroyContext(display_, context_);
        if (surface_ != EGL_NO_SURFACE) eglDestroySurface(display_, surface_);
        // The display is shared by every EGL user in the process, so it is not terminated here.
    }

private:
    EGLDisplay display_ = EGL_NO_DISPLAY;
    EGLSurface surface_ = EGL_NO_SURFACE;
    EGLContext context_ = EGL_NO_CONTEXT;
};

}  // namespace perception

#endif  // OFFSCREEN_CONTEXT_H
