# luau-spring

Critically-damped spring value for smooth UI/animation.

## Overview

Uses the exact closed-form solution to the critically damped
spring-damper ODE -- the same approach behind Unity's `SmoothDamp` --
rather than naive Euler integration of `F = -k*x - c*v`. Euler
integration goes unstable and oscillates at large or uneven timesteps (a
dropped frame); this closed form stays exact and stable at any `dt`,
verified numerically against brute-force ODE integration during
development (the closed-form and a 200,000-substep reference integration
agree to within 1e-4 even at `dt = 0.5`, and stay bounded and convergent
even at `dt = 1.0`, where naive integration of a stiff spring would blow
up).

Works with plain numbers and with any Roblox type that supports vector
addition/subtraction and scalar multiplication (`Vector3`, `Vector2`,
`UDim2`, ...) -- the update only ever uses `+`, `-`, and `* scalar`.

## Usage

```lua
local Spring = require(path.to.Spring)

local spring = Spring.new(0, 6) -- initial value, frequency (higher = snappier)
spring:SetTarget(100)

RunService.Heartbeat:Connect(function(dt)
	local value = spring:Update(dt)
	frame.Position = UDim2.fromOffset(value, 0)
end)
```

Changing the target mid-motion resumes smoothly from the spring's current
position and velocity -- it doesn't snap or restart.

## Notes

- No overshoot from rest: a spring starting at rest and released toward a
  target approaches it monotonically, never crossing past it, which is
  the defining property of critical damping (as opposed to underdamped,
  which oscillates, or overdamped, which approaches more slowly without
  ever crossing).
- Frequency, not a spring constant/damping ratio pair -- this only
  implements the critically-damped case (damping ratio fixed at 1), which
  is what most UI motion wants; it isn't a general-purpose underdamped/
  overdamped spring library.

## License

MIT, see `LICENSE`.
