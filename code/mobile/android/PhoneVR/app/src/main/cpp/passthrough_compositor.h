#ifndef PHONEVR_PASSTHROUGH_COMPOSITOR_H
#define PHONEVR_PASSTHROUGH_COMPOSITOR_H

// Passthrough: shows the phone's rear camera behind the streamed picture.
//
// The ALVR client core (patched, see alvr_get_passthrough_mode()) writes transparency into the
// alpha channel of the stream textures when the dashboard's Video > Passthrough is on. This class
// builds, per eye, a new RGBA texture: first the camera image, then the stream texture blended
// over it. That texture is what gets handed to the Cardboard lens-distortion renderer, which
// knows nothing about transparency, so the camera has to be mixed in before it.
//
// The camera image is not tracked in space: it is what the camera sees right now, cropped and
// scaled to roughly match the field of view of the streamed picture. Camera latency applies.
//
// All functions need the app's GL context current (the render thread).

#include <GLES3/gl3.h>

#include <GLES2/gl2ext.h>
#include <android/log.h>
#include <cmath>
#include <cstring>

namespace phonevr {

    struct PassthroughParams {
        // Camera texture coordinates at the corners of the screen in OpenGL normalised device
        // coordinates, in the order (-1,-1) (1,-1) (-1,1) (1,1), from
        // ArFrame_transformCoordinates2d.
        float cameraUv[4][2];
        // Tangent of the half-angle covered by the camera image, horizontally and vertically
        // (what the screen shows of it, i.e. after ARCore's crop to the screen shape).
        float cameraHalfTanX;
        float cameraHalfTanY;
        // Tangent of the stream's field of view for this eye (all positive): left, right, up, down.
        float tanLeft, tanRight, tanUp, tanDown;
        // Moves the camera picture down by this fraction of the eye image's height (negative: up).
        float shiftDown;
        // See alvr_get_passthrough_premultiplied_alpha().
        bool premultiplied;
    };

    class PassthroughCompositor {
      public:
        // No destructor on purpose: the GL context is gone by the time globals are destroyed.
        // Call destroy() while the context is current.

        bool ready() const { return m_ready; }
        GLuint texture(int eye) const { return m_texture[eye]; }

        // Compiles the shaders and creates one RGBA8 texture and framebuffer per eye. Returns false
        // (and leaves nothing allocated) if anything fails, e.g. no external-image support.
        bool init(int width, int height) {
            destroy();
            const char *ext = (const char *) glGetString(GL_EXTENSIONS);
            if (ext == nullptr || strstr(ext, "GL_OES_EGL_image_external_essl3") == nullptr) {
                return false;
            }

            static const char *kVertex = R"(#version 300 es
out vec2 vUv;
void main() {
    // One big triangle covering the screen, no vertex buffer needed.
    vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));
    vUv = p;
    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}
)";
            // Camera: for each pixel of the eye texture work out the viewing direction (as
            // tangents), find that direction in the camera image, and look up the camera texture
            // there.
            static const char *kCameraFragment = R"(#version 300 es
#extension GL_OES_EGL_image_external_essl3 : require
precision highp float;
precision highp samplerExternalOES;
in vec2 vUv;
out vec4 outColor;
uniform samplerExternalOES uCamera;
uniform vec4 uTan;       // left, right, up, down (positive)
uniform vec2 uCamHalfTan;
uniform float uShiftDown;  // fraction of the eye image height; positive moves the picture down
uniform vec4 uCornerLo;  // uv at ndc (-1,-1), (1,-1)
uniform vec4 uCornerHi;  // uv at ndc (-1,1), (1,1)
void main() {
    float tx = mix(-uTan.x, uTan.y, vUv.x);
    // To move the picture down, look up what is higher up.
    float ty = mix(-uTan.w, uTan.z, vUv.y + uShiftDown);
    vec2 ndc = vec2(tx, ty) / uCamHalfTan;
    if (abs(ndc.x) > 1.0 || abs(ndc.y) > 1.0) {
        outColor = vec4(0.0, 0.0, 0.0, 1.0);  // outside what the camera sees
        return;
    }
    vec2 t = ndc * 0.5 + 0.5;
    vec2 lo = mix(uCornerLo.xy, uCornerLo.zw, t.x);
    vec2 hi = mix(uCornerHi.xy, uCornerHi.zw, t.x);
    vec2 uv = mix(lo, hi, t.y);
    outColor = vec4(texture(uCamera, uv).rgb, 1.0);
}
)";
            static const char *kBlitFragment = R"(#version 300 es
precision highp float;
in vec2 vUv;
out vec4 outColor;
uniform sampler2D uStream;
void main() {
    outColor = texture(uStream, vUv);
}
)";
            m_cameraProgram = link(kVertex, kCameraFragment);
            m_blitProgram = link(kVertex, kBlitFragment);
            if (m_cameraProgram == 0 || m_blitProgram == 0) {
                destroy();
                return false;
            }
            m_uTan = glGetUniformLocation(m_cameraProgram, "uTan");
            m_uCamHalfTan = glGetUniformLocation(m_cameraProgram, "uCamHalfTan");
            m_uShiftDown = glGetUniformLocation(m_cameraProgram, "uShiftDown");
            m_uCornerLo = glGetUniformLocation(m_cameraProgram, "uCornerLo");
            m_uCornerHi = glGetUniformLocation(m_cameraProgram, "uCornerHi");
            m_uCamera = glGetUniformLocation(m_cameraProgram, "uCamera");
            m_uStream = glGetUniformLocation(m_blitProgram, "uStream");

            glGenTextures(2, m_texture);
            glGenFramebuffers(2, m_fbo);
            for (int eye = 0; eye < 2; eye++) {
                glBindTexture(GL_TEXTURE_2D, m_texture[eye]);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                glTexImage2D(GL_TEXTURE_2D,
                             0,
                             GL_RGBA8,
                             width,
                             height,
                             0,
                             GL_RGBA,
                             GL_UNSIGNED_BYTE,
                             nullptr);
                glBindFramebuffer(GL_FRAMEBUFFER, m_fbo[eye]);
                glFramebufferTexture2D(
                    GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, m_texture[eye], 0);
                if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
                    glBindFramebuffer(GL_FRAMEBUFFER, 0);
                    destroy();
                    return false;
                }
            }
            glBindFramebuffer(GL_FRAMEBUFFER, 0);
            glBindTexture(GL_TEXTURE_2D, 0);
            m_width = width;
            m_height = height;
            m_ready = true;
            return true;
        }

        void destroy() {
            if (m_texture[0] != 0 || m_texture[1] != 0) {
                glDeleteTextures(2, m_texture);
            }
            if (m_fbo[0] != 0 || m_fbo[1] != 0) {
                glDeleteFramebuffers(2, m_fbo);
            }
            if (m_cameraProgram != 0) {
                glDeleteProgram(m_cameraProgram);
            }
            if (m_blitProgram != 0) {
                glDeleteProgram(m_blitProgram);
            }
            m_texture[0] = m_texture[1] = 0;
            m_fbo[0] = m_fbo[1] = 0;
            m_cameraProgram = m_blitProgram = 0;
            m_ready = false;
        }

        // Draws camera + stream for one eye into texture(eye). Puts the GL state it touched back,
        // except the texture bindings of the texture units it used.
        void
        compose(int eye, GLuint streamTexture, GLuint cameraTexture, const PassthroughParams &p) {
            if (!m_ready) {
                return;
            }
            GLint prevFbo = 0, prevProgram = 0, prevViewport[4] = {};
            GLboolean wasBlend = glIsEnabled(GL_BLEND);
            GLboolean wasScissor = glIsEnabled(GL_SCISSOR_TEST);
            GLboolean wasDepth = glIsEnabled(GL_DEPTH_TEST);
            GLboolean wasCull = glIsEnabled(GL_CULL_FACE);
            glGetIntegerv(GL_FRAMEBUFFER_BINDING, &prevFbo);
            glGetIntegerv(GL_CURRENT_PROGRAM, &prevProgram);
            glGetIntegerv(GL_VIEWPORT, prevViewport);

            glBindFramebuffer(GL_FRAMEBUFFER, m_fbo[eye]);
            glViewport(0, 0, m_width, m_height);
            glDisable(GL_SCISSOR_TEST);
            glDisable(GL_DEPTH_TEST);
            glDisable(GL_CULL_FACE);
            glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);

            // 1. The camera, opaque.
            glDisable(GL_BLEND);
            glUseProgram(m_cameraProgram);
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_EXTERNAL_OES, cameraTexture);
            glUniform1i(m_uCamera, 0);
            glUniform4f(m_uTan, p.tanLeft, p.tanRight, p.tanUp, p.tanDown);
            glUniform2f(m_uCamHalfTan, p.cameraHalfTanX, p.cameraHalfTanY);
            glUniform1f(m_uShiftDown, p.shiftDown);
            glUniform4f(m_uCornerLo,
                        p.cameraUv[0][0],
                        p.cameraUv[0][1],
                        p.cameraUv[1][0],
                        p.cameraUv[1][1]);
            glUniform4f(m_uCornerHi,
                        p.cameraUv[2][0],
                        p.cameraUv[2][1],
                        p.cameraUv[3][0],
                        p.cameraUv[3][1]);
            glDrawArrays(GL_TRIANGLES, 0, 3);

            // 2. The stream over it, using the transparency ALVR wrote into its alpha channel.
            glEnable(GL_BLEND);
            if (p.premultiplied) {
                glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
            } else {
                glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            }
            glUseProgram(m_blitProgram);
            glBindTexture(GL_TEXTURE_2D, streamTexture);
            glUniform1i(m_uStream, 0);
            glDrawArrays(GL_TRIANGLES, 0, 3);

            glBindTexture(GL_TEXTURE_2D, 0);
            glBindTexture(GL_TEXTURE_EXTERNAL_OES, 0);
            glUseProgram((GLuint) prevProgram);
            glBindFramebuffer(GL_FRAMEBUFFER, (GLuint) prevFbo);
            glViewport(prevViewport[0], prevViewport[1], prevViewport[2], prevViewport[3]);
            if (!wasBlend)
                glDisable(GL_BLEND);
            if (wasScissor)
                glEnable(GL_SCISSOR_TEST);
            if (wasDepth)
                glEnable(GL_DEPTH_TEST);
            if (wasCull)
                glEnable(GL_CULL_FACE);
        }

      private:
        static GLuint compile(GLenum type, const char *source) {
            GLuint shader = glCreateShader(type);
            glShaderSource(shader, 1, &source, nullptr);
            glCompileShader(shader);
            GLint ok = 0;
            glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
            if (!ok) {
                char log[512] = {};
                glGetShaderInfoLog(shader, sizeof(log) - 1, nullptr, log);
                __android_log_print(ANDROID_LOG_ERROR, "PVR-Passthrough", "shader error: %s", log);
                glDeleteShader(shader);
                return 0;
            }
            return shader;
        }

        static GLuint link(const char *vertex, const char *fragment) {
            GLuint vs = compile(GL_VERTEX_SHADER, vertex);
            GLuint fs = compile(GL_FRAGMENT_SHADER, fragment);
            if (vs == 0 || fs == 0) {
                if (vs != 0)
                    glDeleteShader(vs);
                if (fs != 0)
                    glDeleteShader(fs);
                return 0;
            }
            GLuint program = glCreateProgram();
            glAttachShader(program, vs);
            glAttachShader(program, fs);
            glLinkProgram(program);
            glDeleteShader(vs);
            glDeleteShader(fs);
            GLint ok = 0;
            glGetProgramiv(program, GL_LINK_STATUS, &ok);
            if (!ok) {
                char log[512] = {};
                glGetProgramInfoLog(program, sizeof(log) - 1, nullptr, log);
                __android_log_print(ANDROID_LOG_ERROR, "PVR-Passthrough", "link error: %s", log);
                glDeleteProgram(program);
                return 0;
            }
            return program;
        }

        bool m_ready = false;
        int m_width = 0, m_height = 0;
        GLuint m_texture[2] = {0, 0};
        GLuint m_fbo[2] = {0, 0};
        GLuint m_cameraProgram = 0, m_blitProgram = 0;
        GLint m_uShiftDown = -1;
        GLint m_uTan = -1, m_uCamHalfTan = -1, m_uCornerLo = -1, m_uCornerHi = -1, m_uCamera = -1,
              m_uStream = -1;
    };

}   // namespace phonevr

#endif
