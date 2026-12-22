# Renderer: feature author guide

`engine/render/renderer.h`. Frame: camera-relative metres, x East, y Up, z South (`Camera::relative(ned)`, `nedToRender`).

## Frame
```
r.beginFrame(camera, params);   // exposure, Frame UBO, atmosphere LUTs
feature.prepare(...);           // your off-screen passes (shadow map, clouds): own FBOs, own state
r.endFrame(targetFbo);          // scene FBO: Opaque, Sky, Transparent -> present (Post) -> UI on targetFbo
```
## Features
Derive `IRenderFeature`: `name()`, `passMask()` (`passBit(Pass::Opaque)` ...), `init(r, &log)`, `draw(ctx)`, optional
`resize`, `onContextLost`. Register with `r.addFeature(&f, &log)` (calls `init`; draw order = registration order).
The renderer does not own features: keep them alive while registered. `shutdown()` forgets them without calling them.

Rules in `draw`:
- Set everything you need through `ctx.state` (depth, blend, cull, program, VAO, textures). After raw GL changes of
  any cached state call `ctx.state.invalidate()`. Leave scissor off.
- Depth: `ctx.state.depth(true, write, ctx.renderer.sceneDepthFunc())`. Draw opaque front to back.
- Do not bind other framebuffers. Call `ctx.renderer.countDraw(triangles)` per draw call.
- Do not start GL TIME_ELAPSED queries (the pass query is active). Off-screen passes may use their own `gl::PassTimer`.
- UI and Post passes draw at output size (`width()/height()`) on the target; its depth is undefined, do not depth test.
- Screen-space maths in scene passes uses `uViewport` (render size changes with dynamic resolution).

## Programs
`shaderlib::buildProgram(prog, name, vsBody, fsBody, extraDefines, &log, integrator)`. Bodies have no `#version`.
Both stages get: header (`highp`), global defines (`DEPTH_REVERSED` | `DEPTH_LOG`, `OUTPUT_HDR`), your defines,
`Frame` UBO (+ `PI`), `finalizeClip`, `logDepthFragment`, `finalizeColor`, `acesFitted`, `linearToSrgb`, `ign`, and
atmosphere helpers: `skyRadiance(dir)`, `sunIlluminance()`, `skyIrradiance(n)`, `transmittanceToTop`,
`aerialPerspective(p)`, `applyAerialPerspective(color, p)`. `integrator` adds `integrateScattering`.
- Vertex: `gl_Position = finalizeClip(uViewProj * vec4(rel, 1.0));`
- Fragment: `oColor = finalizeColor(applyAerialPerspective(exposedColour, rel), alpha);` with
  `exposed = albedo / PI * (sunIlluminance() * NdotL * shadow + skyIrradiance(n))`.
- Log depth with large near-camera triangles: in `#ifdef DEPTH_LOG` write
  `gl_FragDepth = logDepthFragment(dot(rel, uCamFwd.xyz));` (vertex-only is accurate only for small triangles).
- Reserved: uniform block 0, texture units 12..15. Yours: units 0..11, blocks >= 1 (`prog.bindBlock`, `prog.sampler`).

## Shadows
The shadow-map owner renders in its `prepare` and calls `drawShadow` on every `r.shadowCasters()` entry; casters
register with `r.addShadowCaster(this)`. `ShadowContext` gives the light view-projection (GL -1..1 clip; reversed-Z is
only active during the scene pass), a culling sphere and the state cache. Build caster programs with
`"#define SHADOW_PASS 1\n"` and `uniform mat4 uLightVP`. Receivers bind the map themselves (units 0..11).

## GL objects, context loss
Use `gl::Buffer/VertexArray/Texture/Renderbuffer/Framebuffer/Program`; they never delete names of a lost context.
On loss: `r.onContextLost()` (features alive), then `init` and `addFeature` again. `full-screen` draws:
`r.sky().fullscreenVao()` + the `FullscreenVS` snippet, `glDrawArrays(GL_TRIANGLES, 0, 3)`.

## Stats and quality
`r.stats()`: `passMs[Pass]` plus `passMs[kTimerLuts]` (GPU via EXT_disjoint_timer_query, a few frames late; else CPU
submit time), `frameMs`, `cpuFrameMs`, `drawCalls`, `triangles`, `renderW/H`, `ev100`. `timer().flushBlocking()` in tests.
`QualitySettings::preset(Low|Medium|High)`; `quality()` returns the effective values after fallbacks. Dynamic
resolution (off by default, `setDynamicResolution(true)`) sees only the renderer's passes: a frame owner with costly
off-screen passes should call `setRenderScale(suggestRenderScale(totalMs, budgetMs))` itself.
