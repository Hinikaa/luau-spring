-- Runnable under lua5.1, luajit, or luau: lua5.1 test.lua
local Spring = require("Spring")

local passed = 0
local total = 0

local function run_test(name, fn)
	total = total + 1
	fn()
	passed = passed + 1
	print(string.format("  [PASS] %s", name))
end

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

local function test_underdamped_overshoots_and_converges()
	local spring = Spring.new(100, 6, 0.35)
	spring:SetTarget(0)
	local minPos = 100
	local pos = 100
	for _ = 1, 480 do
		pos = spring:Update(1 / 60)
		if pos < minPos then
			minPos = pos
		end
	end
	assert(minPos < -5, "expected underdamped spring to overshoot below target, minPos=" .. tostring(minPos))
	assert(math.abs(pos) < 0.01, "expected underdamped spring to settle near target, got " .. tostring(pos))
end

local function test_undamped_oscillates_with_constant_amplitude()
	local spring = Spring.new(10, 4, 0)
	spring:SetTarget(0)
	local maxAbs = 0
	for _ = 1, 600 do
		local p = spring:Update(1 / 60)
		if math.abs(p) > maxAbs then
			maxAbs = math.abs(p)
		end
	end
	assert(math.abs(maxAbs - 10) < 0.02, "expected undamped spring amplitude ~10, got " .. tostring(maxAbs))
	local energy = 0.5 * (spring.frequency * spring.position) ^ 2 + 0.5 * spring.velocity ^ 2
	local initialEnergy = 0.5 * (4 * 10) ^ 2
	assert(math.abs(energy - initialEnergy) < 1e-6, "expected undamped total energy to be conserved")
end

local function test_overdamped_converges_slower_without_overshoot()
	local crit = Spring.new(100, 6, 1.0)
	local over = Spring.new(100, 6, 2.5)
	crit:SetTarget(0)
	over:SetTarget(0)

	local overshot = false
	for _ = 1, 30 do
		crit:Update(1 / 60)
		local p = over:Update(1 / 60)
		if p < 0 then
			overshot = true
		end
	end
	assert(overshot == false, "expected overdamped spring to never overshoot")
	assert(over.position > crit.position, "expected overdamped spring to lag behind critically damped spring")

	for _ = 1, 600 do
		over:Update(1 / 60)
	end
	assert(math.abs(over.position) < 0.001, "expected overdamped spring to eventually converge, got " .. tostring(over.position))
end

local function test_overdamped_extreme_damping_stays_finite()
	local spring = Spring.new(100, 4, 1000)
	spring:SetTarget(0)
	local pos = spring:Update(0.5)
	assert(pos == pos and pos < 100 and pos > 0, "expected finite monotonic step under extreme damping, got " .. tostring(pos))
end

local function test_closed_form_dt_invariance()
	local ratios = { 0.25, 1.0, 2.2 }
	for _, zeta in ipairs(ratios) do
		local single = Spring.new(100, 5, zeta)
		local sub = Spring.new(100, 5, zeta)
		single:SetTarget(20)
		sub:SetTarget(20)
		single:Impulse(-30)
		sub:Impulse(-30)

		single:Update(0.5)
		for _ = 1, 500 do
			sub:Update(0.001)
		end

		assert(math.abs(single.position - sub.position) < 1e-9,
			string.format("position mismatch at zeta=%.2f: %g vs %g", zeta, single.position, sub.position))
		assert(math.abs(single.velocity - sub.velocity) < 1e-8,
			string.format("velocity mismatch at zeta=%.2f: %g vs %g", zeta, single.velocity, sub.velocity))
	end
end

local function test_impulse_and_is_at_rest()
	local spring = Spring.new(0, 6, 1.0)
	assert(spring:IsAtRest() == true, "expected newly created spring to be at rest")

	spring:Impulse(120)
	assert(spring:IsAtRest() == false, "expected spring with impulse velocity to not be at rest")

	local peak = 0
	for _ = 1, 300 do
		local p = spring:Update(1 / 60)
		if p > peak then
			peak = p
		end
	end
	assert(peak > 5, "expected positive velocity impulse to move spring significantly above 0")
	assert(spring:IsAtRest() == true, "expected spring to return to rest after settling")

	spring:SetTarget(10)
	assert(spring:IsAtRest(1e-4) == false, "expected spring to not be at rest after target change")
	assert(spring:IsAtRest(20) == true, "expected custom large epsilon to report at rest")
end

local function test_snap()
	local spring = Spring.new(0, 6, 0.5)
	spring:SetTarget(100)
	spring:Update(0.1)
	assert(math.abs(spring.velocity) > 1, "expected nonzero velocity mid-flight")

	spring:Snap(42)
	assert(spring.position == 42 and spring.target == 42 and spring.velocity == 0,
		"expected Snap(42) to set position, target, and zero velocity")
	assert(spring:IsAtRest() == true, "expected spring to be at rest immediately after Snap")

	spring:SetTarget(80)
	spring:Update(0.05)
	spring:Snap()
	assert(spring.position == 80 and spring.velocity == 0 and spring:IsAtRest(),
		"expected Snap() with no args to snap position to current target and zero velocity")
end

local function test_vector_tables_xyz_XY_array()
	-- {x=, y=, z=} table
	local initial = { x = 0, y = 0, z = 0 }
	local s3 = Spring.new(initial, 8, 0.7)
	initial.x = 999 -- mutating input table must not affect spring state
	assert(s3.position.x == 0, "expected Spring.new to clone initial table")

	s3:SetTarget({ x = 100, y = -50, z = 25 })
	s3:Impulse({ x = 10, y = 0, z = -100 })
	assert(s3:IsAtRest() == false, "expected 3D table spring to not be at rest")

	local mid = s3:Update(1 / 60)
	assert(mid.x > 0 and mid.y < 0 and mid.z < 0, "expected impulse + target motion on table axes")

	for _ = 1, 300 do
		s3:Update(1 / 60)
	end
	assert(s3:IsAtRest(1e-3), "expected 3D table spring to settle at target")
	assert(math.abs(s3.position.x - 100) < 1e-3 and math.abs(s3.position.y + 50) < 1e-3 and math.abs(s3.position.z - 25) < 1e-3,
		"expected 3D table position to match target")
	assert(mid.x ~= s3.position.x, "expected previous Update() return value not to be mutated in-place")

	-- {X=, Y=} table
	local s2 = Spring.new({ X = 10, Y = 20 }, 6, 1.0)
	s2:SetTarget({ X = 0, Y = 0 })
	for _ = 1, 300 do
		s2:Update(1 / 60)
	end
	assert(s2:IsAtRest(1e-3), "expected {X=, Y=} table spring to converge and rest")

	-- Array table
	local sArr = Spring.new({ 0, 0, 0 }, 6, 1.2)
	sArr:SetTarget({ 10, 20, 30 })
	for _ = 1, 300 do
		sArr:Update(1 / 60)
	end
	assert(sArr:IsAtRest(1e-3), "expected array table spring to converge and rest")
	assert(math.abs(sArr.position[1] - 10) < 1e-3 and math.abs(sArr.position[2] - 20) < 1e-3 and math.abs(sArr.position[3] - 30) < 1e-3,
		"expected array components to match target")

	-- Snap on table
	s3:Snap({ x = 5, y = 6, z = 7 })
	assert(s3.position.x == 5 and s3.velocity.x == 0 and s3:IsAtRest(), "expected Snap on table spring to reset state")
end

local function test_metatable_vector_compatibility()
	local Vec2 = {}
	Vec2.__index = Vec2
	function Vec2.new(x, y)
		return setmetatable({ x = x, y = y }, Vec2)
	end
	function Vec2.__add(a, b)
		return Vec2.new(a.x + b.x, a.y + b.y)
	end
	function Vec2.__sub(a, b)
		return Vec2.new(a.x - b.x, a.y - b.y)
	end
	function Vec2.__mul(a, s)
		return Vec2.new(a.x * s, a.y * s)
	end

	local s = Spring.new(Vec2.new(0, 0), 8, 1.0)
	s:SetTarget(Vec2.new(40, -20))
	s:Impulse(Vec2.new(0, 10))
	for _ = 1, 240 do
		s:Update(1 / 60)
	end
	assert(s:IsAtRest(1e-3), "expected metatable Vec2 spring to converge and report at rest")
	assert(math.abs(s.position.x - 40) < 1e-3 and math.abs(s.position.y + 20) < 1e-3,
		"expected metatable Vec2 components to reach target")
end

local function test_setters_and_zero_dt()
	local s = Spring.new(10, 4, 1.0)
	s:SetFrequency(12)
	s:SetDampingRatio(0.4)
	s:SetTarget(20)
	local p0 = s:Update(0)
	assert(p0 == 10, "expected dt=0 to leave position unchanged")
	assert(s.frequency == 12 and s.dampingRatio == 0.4, "expected setters to update spring parameters")
end

print("Running luau-spring test suite:")
run_test("converges to target (critically damped)", test_converges_to_target)
run_test("does not overshoot from rest (critically damped)", test_does_not_overshoot_from_rest)
run_test("stable at large timestep (dt = 1.0)", test_stable_at_large_timestep)
run_test("settled spring stays settled", test_settled_spring_stays_settled)
run_test("changing target resumes motion from current state", test_changing_target_resumes_motion_from_current_state)
run_test("higher frequency settles faster", test_higher_frequency_settles_faster)
run_test("underdamped overshoots and converges (zeta = 0.35)", test_underdamped_overshoots_and_converges)
run_test("undamped oscillates with conserved energy (zeta = 0)", test_undamped_oscillates_with_constant_amplitude)
run_test("overdamped converges slower without overshoot (zeta = 2.5)", test_overdamped_converges_slower_without_overshoot)
run_test("overdamped extreme damping stays finite (zeta = 1000)", test_overdamped_extreme_damping_stays_finite)
run_test("closed-form dt invariance across all regimes", test_closed_form_dt_invariance)
run_test("Impulse and IsAtRest behavior", test_impulse_and_is_at_rest)
run_test("Snap resets position, target, and velocity", test_snap)
run_test("vector-like tables ({x,y,z}, {X,Y}, array)", test_vector_tables_xyz_XY_array)
run_test("metatable vector compatibility (Roblox-style +, -, *)", test_metatable_vector_compatibility)
run_test("SetFrequency, SetDampingRatio, and dt=0 guard", test_setters_and_zero_dt)

print(string.format("%d/%d tests passed (ok)", passed, total))
