<div align="center">
  <img src="logo.png" alt="luau-spring logo" width="110" />
  <h1>luau-spring</h1>
  <p>Exact closed-form damped spring interpolation for Luau, Lua 5.1, and LuaJIT with zero dependencies.</p>

  <p>
    <a href="https://github.com/Hinikaa/luau-spring/actions/workflows/ci.yml"><img src="https://github.com/Hinikaa/luau-spring/actions/workflows/ci.yml/badge.svg" alt="CI" /></a>
    <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-ff9e64.svg" alt="License: MIT" /></a>
    <img src="https://img.shields.io/badge/Lua-5.1%20%7C%20LuaJIT%20%7C%20Luau-ff9e64.svg" alt="Lua 5.1 | LuaJIT | Luau" />
    <img src="https://img.shields.io/badge/dependencies-0-ff9e64.svg" alt="Zero Dependencies" />
  </p>

  <p>
    <img src="demo.gif" alt="luau-spring demo" />
  </p>
</div>

## What is luau-spring?

`luau-spring` is a single-file spring solver for UI animation, cameras, and gameplay feel. Instead of running naive Euler substeps that explode on a dropped frame, it evaluates the exact analytical solution to the damped harmonic oscillator ODE across all three damping regimes: underdamped (`dampingRatio < 1`), critically damped (`dampingRatio = 1`), and overdamped (`dampingRatio > 1`).

It works identically across Lua 5.1, LuaJIT, and Roblox Luau without any Luau-only syntax extensions, and animates scalar numbers, plain vector-like tables (`{x=, y=, z=}`, `{X=, Y=}`, arrays), and operator-overloaded types (`Vector3`, `Vector2`).

## Install

Copy `Spring.lua` into your project (or drop it into `ReplicatedStorage` in Roblox):

```bash
curl -O https://raw.githubusercontent.com/Hinikaa/luau-spring/main/Spring.lua
```

Run the test suite locally with Lua 5.1 and LuaJIT:

```bash
make test
```

## Quick tour

**1. Scalar UI motion (critically damped by default)**

```lua
local Spring = require("Spring")

local spring = Spring.new(0, 6) -- initial = 0, frequency = 6 rad/s, dampingRatio = 1.0
spring:SetTarget(100)

-- Inside your frame loop:
local pos = spring:Update(dt)
if spring:IsAtRest() then
	-- settled within 1e-4 of target and velocity
end
```

**2. Underdamped bounce + impulse**

```lua
local bounce = Spring.new(0, 12, 0.35) -- zeta < 1 overshoots and rings
bounce:SetTarget(1)
bounce:Impulse(8) -- add an instantaneous velocity kick

for _ = 1, 60 do
	local value = bounce:Update(1 / 60)
end

bounce:Snap(0) -- instantly reset position & target to 0 with zero velocity
```

**3. Vector-like tables and Roblox types**

```lua
-- Plain tables ({x,y,z}, {X,Y}, or arrays {1,2,3}) work out of the box
local posSpring = Spring.new({ x = 0, y = 0, z = 0 }, 8, 0.7)
posSpring:SetTarget({ x = 10, y = 5, z = -4 })
posSpring:Impulse({ x = 0, y = 20, z = 0 })

local current = posSpring:Update(dt) -- returns { x = ..., y = ..., z = ... }

-- Operator-overloaded Roblox types work with the exact same API
local vecSpring = Spring.new(Vector3.new(0, 0, 0), 8, 1.0)
vecSpring:SetTarget(Vector3.new(0, 10, 0))
```

## API reference

| Method / Field | Description |
| :--- | :--- |
| `Spring.new(initial, frequency?, dampingRatio?)` | Creates a spring at `initial` with angular `frequency` (default `4` rad/s) and `dampingRatio` (default `1.0`). |
| `spring:Update(dt)` | Advances the spring by `dt` seconds using the closed-form transition matrix and returns the new `position`. |
| `spring:SetTarget(target)` | Updates `target` without resetting `position` or `velocity`. |
| `spring:SetFrequency(frequency)` | Updates natural angular frequency $\omega$ (rad/s). |
| `spring:SetDampingRatio(dampingRatio)` | Updates damping ratio $\zeta$ (`<1` underdamped, `1` critically damped, `>1` overdamped). |
| `spring:Impulse(vel)` | Adds `vel` instantaneously to `velocity`. |
| `spring:Snap(value?)` | Sets `position` (and `target` when `value` is given) and zeroes `velocity`. |
| `spring:IsAtRest(epsilon?)` | Returns `true` when both displacement from `target` and `velocity` are within `epsilon` (default `1e-4`). |
| `spring.position` | Current position value (scalar, plain table, or vector userdata). |
| `spring.velocity` | Current velocity value. |
| `spring.target` | Current target value. |
| `spring.frequency` | Natural angular frequency $\omega$ in rad/s. |
| `spring.dampingRatio` | Damping ratio $\zeta$. |

## What luau-spring doesn't do

- **No continuous target-velocity tracking:** `SetTarget` updates a piecewise-constant target; it does not differentiate a moving target's velocity (`SmoothDamp`-style target prediction is left to the caller).
- **No tween timelines or easing curves:** If you want fixed-duration bezier/back/bounce curves, use `TweenService` or a dedicated tween library.
- **No Roblox `RunService` auto-binding:** You call `spring:Update(dt)` from your own loop, keeping the module pure and engine-agnostic.

## How it compares

| Library / Approach | Timestep Stability | All 3 Damping Regimes | Plain Tables + Roblox Vectors | Pure Lua 5.1 + Luau |
| :--- | :--- | :--- | :--- | :--- |
| **`luau-spring`** | Exact closed-form (any `dt`) | Under / Critical / Over | Yes (both) | Yes (zero deps) |
| Naive Euler (`F = -kx - cv`) | Unstable at large `dt` | Yes (with instability) | Manual | Yes |
| Quenty `Nevermore` Spring | Closed-form | Undamped / Under / Critical / Over | Roblox vectors only | Luau-oriented |
| `TweenService` | Exact (fixed duration) | N/A (not velocity-continuous) | Roblox properties only | Roblox only |

## Under the hood

`Spring:Update(dt)` solves the linear second-order ODE:

$$\ddot{x} + 2\zeta\omega\dot{x} + \omega^2 x = 0, \qquad x(t) = p(t) - \text{target}$$

Because the system is linear and isotropic across coordinates, each step computes a $2 \times 2$ scalar state-transition matrix $(p_{\text{pos}}, p_{\text{vel}}, v_{\text{pos}}, v_{\text{vel}})$ once per `Update(dt)` and applies it uniformly to scalars, plain tables, or userdata vectors:

- **Critically damped ($|\zeta - 1| < 10^{-6}$):** Repeated root $r = -\omega$ gives $(1 + \omega t)e^{-\omega t}$ and $t e^{-\omega t}$, matching `SmoothDamp` with zero overshoot from rest.
- **Underdamped ($\zeta < 1$):** Damped frequency $\omega_d = \omega\sqrt{1 - \zeta^2}$ drives decaying sinusoids $e^{-\zeta\omega t}\cos(\omega_d t)$ and $\sin(\omega_d t)$.
- **Overdamped ($\zeta > 1$):** Two real negative roots $r_2 = -\omega(\zeta + \sqrt{\zeta^2 - 1})$ and rationalized $r_1 = -\omega / (\zeta + \sqrt{\zeta^2 - 1})$ avoid catastrophic cancellation at high damping and prevent `exp` overflow for large `dt`.

## License

[MIT](LICENSE)
