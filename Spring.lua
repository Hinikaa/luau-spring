-- Damped harmonic oscillator spring for smooth UI, camera, and gameplay motion.
-- Uses the exact closed-form analytical solution to the damped spring-damper ODE
-- (x'' + 2 * zeta * omega * x' + omega^2 * x = 0) across all three damping
-- regimes: underdamped (zeta < 1), critically damped (zeta = 1), and overdamped
-- (zeta > 1). Unlike naive Euler integration, the closed form stays exact and
-- unconditionally stable at any timestep dt.
--
-- Compatible with Lua 5.1, LuaJIT, and Luau. Works seamlessly with scalar
-- numbers, plain vector-like tables ({x=, y=, z=}, {X=, Y=}, arrays {1, 2}),
-- and Roblox/metatable types that support +, -, and * scalar (Vector3, Vector2).

local Spring = {}
Spring.__index = Spring

local EPSILON_REGIME = 1e-6

local function isPlainTable(value)
	if type(value) ~= "table" then
		return false
	end
	local mt = getmetatable(value)
	return mt == nil or mt.__add == nil
end

local function cloneValue(value)
	if isPlainTable(value) then
		local copy = {}
		for k, v in pairs(value) do
			copy[k] = v
		end
		return copy
	end
	return value
end

local function zeroValue(value)
	if type(value) == "number" then
		return 0
	end
	if isPlainTable(value) then
		local zero = {}
		for k, v in pairs(value) do
			if type(v) == "number" then
				zero[k] = 0
			else
				zero[k] = v
			end
		end
		return zero
	end
	return value * 0
end

local function computeTransitionMatrix(omega, zeta, dt)
	if omega <= 0 then
		return 1, dt, 0, 1
	end

	if math.abs(zeta - 1) < EPSILON_REGIME then
		-- Critically damped: double root r = -omega
		local expTerm = math.exp(-omega * dt)
		local omegaDt = omega * dt
		local pPos = (1 + omegaDt) * expTerm
		local pVel = dt * expTerm
		local vPos = -(omega * omegaDt) * expTerm
		local vVel = (1 - omegaDt) * expTerm
		return pPos, pVel, vPos, vVel
	elseif zeta < 1 then
		-- Underdamped (oscillatory): zeta >= 0
		if zeta < 0 then
			zeta = 0
		end
		local alpha = zeta * omega
		local omegaD = omega * math.sqrt(1 - zeta * zeta)
		local expTerm = math.exp(-alpha * dt)
		local angle = omegaD * dt
		local cosTerm = math.cos(angle)
		local sinTerm = math.sin(angle)
		local alphaOverWd = alpha / omegaD

		local pPos = expTerm * (cosTerm + alphaOverWd * sinTerm)
		local pVel = expTerm * (sinTerm / omegaD)
		local vPos = -expTerm * ((omega * omega) / omegaD) * sinTerm
		local vVel = expTerm * (cosTerm - alphaOverWd * sinTerm)
		return pPos, pVel, vPos, vVel
	else
		-- Overdamped: two distinct negative real roots r1 > r2
		local sqrtTerm = math.sqrt(zeta * zeta - 1)
		local sum = zeta + sqrtTerm
		-- Rationalized r1 avoids catastrophic cancellation when zeta is large
		local r1 = -omega / sum
		local r2 = -omega * sum
		local twoGamma = 2 * omega * sqrtTerm

		local e1 = math.exp(r1 * dt)
		local e2 = math.exp(r2 * dt)

		local pPos = (r1 * e2 - r2 * e1) / twoGamma
		local pVel = (e1 - e2) / twoGamma
		local vPos = ((omega * omega) * (e2 - e1)) / twoGamma
		local vVel = (r1 * e1 - r2 * e2) / twoGamma
		return pPos, pVel, vPos, vVel
	end
end

local function getMagnitude(vec)
	if type(vec) == "number" then
		return math.abs(vec)
	end
	local okMag, mag = pcall(function()
		return vec.Magnitude
	end)
	if okMag and type(mag) == "number" then
		return mag
	end
	local maxComp = 0
	for _, field in ipairs({ "x", "y", "z", "w", "X", "Y", "Z", "W" }) do
		local ok, val = pcall(function()
			return vec[field]
		end)
		if ok and type(val) == "number" then
			local a = math.abs(val)
			if a > maxComp then
				maxComp = a
			end
		elseif ok and type(val) == "userdata" then
			-- Support UDim2-like nested X.Scale / X.Offset fields
			local okUDim, scale, offset = pcall(function()
				return val.Scale, val.Offset
			end)
			if okUDim and type(scale) == "number" and type(offset) == "number" then
				maxComp = math.max(maxComp, math.abs(scale), math.abs(offset))
			end
		end
	end
	return maxComp
end

--- Create a new spring.
--- initial: scalar number, vector-like table ({x=, y=}, {X=, Y=}, array), or vector userdata.
--- frequency: natural angular frequency in rad/s (default 4; higher settles faster).
--- dampingRatio: damping ratio zeta (default 1.0: critically damped; <1 underdamped; >1 overdamped).
function Spring.new(initial, frequency, dampingRatio)
	if frequency == nil then
		frequency = 4
	end
	if dampingRatio == nil then
		dampingRatio = 1.0
	end
	return setmetatable({
		target = cloneValue(initial),
		position = cloneValue(initial),
		velocity = zeroValue(initial),
		frequency = frequency,
		dampingRatio = dampingRatio,
	}, Spring)
end

--- Set a new target value without resetting position or velocity.
function Spring:SetTarget(target)
	self.target = cloneValue(target)
end

--- Set natural angular frequency in rad/s.
function Spring:SetFrequency(frequency)
	self.frequency = frequency
end

--- Set damping ratio (1.0 = critically damped, < 1 = underdamped, > 1 = overdamped).
function Spring:SetDampingRatio(dampingRatio)
	self.dampingRatio = dampingRatio
end

--- Apply an instantaneous velocity impulse.
function Spring:Impulse(vel)
	if type(self.velocity) == "number" then
		self.velocity = self.velocity + vel
		return
	end
	if isPlainTable(self.velocity) then
		local nextVel = {}
		for k, v in pairs(self.velocity) do
			if type(v) == "number" then
				nextVel[k] = v + (vel[k] or 0)
			else
				nextVel[k] = v
			end
		end
		self.velocity = nextVel
		return
	end
	self.velocity = self.velocity + vel
end

--- Instantly snap position (and target if value is provided) and zero velocity.
function Spring:Snap(value)
	if value ~= nil then
		self.target = cloneValue(value)
		self.position = cloneValue(value)
		self.velocity = zeroValue(value)
	else
		self.position = cloneValue(self.target)
		self.velocity = zeroValue(self.target)
	end
end

--- Return true when both displacement from target and velocity are within epsilon.
function Spring:IsAtRest(epsilon)
	if epsilon == nil then
		epsilon = 1e-4
	end
	if type(self.position) == "number" then
		return math.abs(self.position - self.target) <= epsilon
			and math.abs(self.velocity) <= epsilon
	end
	if isPlainTable(self.position) then
		for k, posVal in pairs(self.position) do
			if type(posVal) == "number" then
				local tgtVal = self.target[k] or 0
				local velVal = self.velocity[k] or 0
				if math.abs(posVal - tgtVal) > epsilon or math.abs(velVal) > epsilon then
					return false
				end
			end
		end
		for k, tgtVal in pairs(self.target) do
			if type(tgtVal) == "number" and self.position[k] == nil then
				local velVal = self.velocity[k] or 0
				if math.abs(tgtVal) > epsilon or math.abs(velVal) > epsilon then
					return false
				end
			end
		end
		return true
	end
	local diff = self.position - self.target
	return getMagnitude(diff) <= epsilon and getMagnitude(self.velocity) <= epsilon
end

--- Advance the spring by dt seconds and return the new position.
function Spring:Update(dt)
	if dt <= 0 then
		return self.position
	end

	local pPos, pVel, vPos, vVel = computeTransitionMatrix(self.frequency, self.dampingRatio, dt)

	if type(self.position) == "number" then
		local x = self.position - self.target
		local v = self.velocity
		self.position = self.target + (pPos * x + pVel * v)
		self.velocity = vPos * x + vVel * v
		return self.position
	end

	if isPlainTable(self.position) then
		local nextPos = {}
		local nextVel = {}
		for k, posVal in pairs(self.position) do
			if type(posVal) == "number" then
				local tgtVal = self.target[k] or 0
				local velVal = self.velocity[k] or 0
				local x = posVal - tgtVal
				nextPos[k] = tgtVal + (pPos * x + pVel * velVal)
				nextVel[k] = vPos * x + vVel * velVal
			else
				nextPos[k] = posVal
				nextVel[k] = self.velocity[k]
			end
		end
		self.position = nextPos
		self.velocity = nextVel
		return self.position
	end

	local x = self.position - self.target
	local v = self.velocity
	self.position = self.target + (x * pPos + v * pVel)
	self.velocity = x * vPos + v * vVel
	return self.position
end

return Spring
