-- Critically-damped spring value for smooth UI/animation. Uses the exact
-- closed-form solution to the critically damped spring-damper ODE (the
-- same approach behind Unity's SmoothDamp), not naive Euler integration
-- of F = -k*x - c*v -- Euler integration goes unstable and oscillates at
-- large or uneven timesteps (a dropped frame), while this closed form
-- stays exact and stable at any dt, verified numerically against
-- brute-force ODE integration during development.
--
-- Works with plain numbers and with any Roblox type that supports vector
-- addition/subtraction and scalar multiplication (Vector3, Vector2,
-- UDim2, ...) since the update only ever uses +, -, and *scalar.

local Spring = {}
Spring.__index = Spring

--- frequency: response speed in roughly rad/s -- higher settles faster.
--- 4 is a reasonable, slightly brisk default for UI motion.
function Spring.new(initial, frequency)
	return setmetatable({
		target = initial,
		position = initial,
		velocity = initial * 0,
		frequency = frequency or 4,
	}, Spring)
end

function Spring:SetTarget(target)
	self.target = target
end

function Spring:SetFrequency(frequency)
	self.frequency = frequency
end

--- Advances the spring by dt seconds and returns the new position.
function Spring:Update(dt)
	local omega = self.frequency
	local x = self.position - self.target
	local v = self.velocity

	local expTerm = math.exp(-omega * dt)
	local newX = (x + (v + x * omega) * dt) * expTerm
	local newV = (v - (v + x * omega) * (omega * dt)) * expTerm

	self.position = self.target + newX
	self.velocity = newV

	return self.position
end

return Spring
