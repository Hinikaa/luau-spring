-- Runnable under lua5.1 or luau: lua5.1 test.lua
local Spring = require("Spring")

local function test_converges_to_target()
	local spring = Spring.new(100, 4)
	spring:SetTarget(0)
	local pos
	for _ = 1, 300 do
		pos = spring:Update(1 / 60)
	end
	assert(math.abs(pos) < 0.001, "expected the spring to converge close to target, got " .. tostring(pos))
end

local function test_does_not_overshoot_from_rest()
	-- critically damped, starting at rest: should approach monotonically
	-- from above without crossing below the target
	local spring = Spring.new(100, 4)
	spring:SetTarget(0)
	local overshot = false
	for _ = 1, 300 do
		local pos = spring:Update(1 / 60)
		if pos < 0 then
			overshot = true
		end
	end
	assert(overshot == false, "expected a critically damped spring at rest to never overshoot the target")
end

local function test_stable_at_large_timestep()
	-- naive Euler integration of a stiff spring blows up at a large dt;
	-- the closed-form solution used here should stay bounded and converge
	local spring = Spring.new(100, 4)
	spring:SetTarget(0)
	local pos
	for _ = 1, 20 do
		pos = spring:Update(1.0) -- huge dt relative to 1/frequency
	end
	assert(pos == pos, "expected a finite result, got NaN") -- NaN ~= NaN in IEEE 754
	assert(math.abs(pos) < 1e-10, "expected convergence even at a large, unstable-for-euler timestep")
end

local function test_settled_spring_stays_settled()
	local spring = Spring.new(5, 4)
	spring:SetTarget(5)
	local pos = spring:Update(1 / 60)
	assert(pos == 5, "expected an already-settled spring with zero error to remain exactly at target")
end

local function test_changing_target_resumes_motion_from_current_state()
	local spring = Spring.new(0, 4)
	spring:SetTarget(10)
	for _ = 1, 30 do
		spring:Update(1 / 60)
	end
	local midPos = spring.position
	assert(midPos > 0 and midPos < 10, "expected the spring to be partway toward the first target")

	spring:SetTarget(0)
	local pos
	for _ = 1, 300 do
		pos = spring:Update(1 / 60)
	end
	assert(math.abs(pos) < 0.001, "expected the spring to converge to the new target from its current state")
end

local function test_higher_frequency_settles_faster()
	local slow = Spring.new(100, 2)
	local fast = Spring.new(100, 10)
	slow:SetTarget(0)
	fast:SetTarget(0)
	local slowPos, fastPos
	for _ = 1, 30 do
		slowPos = slow:Update(1 / 60)
		fastPos = fast:Update(1 / 60)
	end
	assert(math.abs(fastPos) < math.abs(slowPos), "expected a higher frequency to have moved further toward target in the same time")
end

test_converges_to_target()
test_does_not_overshoot_from_rest()
test_stable_at_large_timestep()
test_settled_spring_stays_settled()
test_changing_target_resumes_motion_from_current_state()
test_higher_frequency_settles_faster()

print("ok")
