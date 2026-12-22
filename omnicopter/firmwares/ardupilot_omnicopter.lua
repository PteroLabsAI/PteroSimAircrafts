-- The Omnicopter for ArduCopter's scripted 6-DoF frame: its eight rotors, and which way up it flies.
-- It moves and holds its place without leaning. In Acro the sticks turn it over while its thrust stays
-- straight up; AltHold and Loiter keep the attitude they left it in, a change to Stabilize, RTL or Land
-- levels it in the air. It takes off the way up it lies.

local FRAME_CLASS_6DOF = 16
if param:get('FRAME_CLASS') ~= FRAME_CLASS_6DOF then
  return
end

-- {motor, roll, pitch, yaw, up, forward, right}: the least-squares inverse of the rotors' thrusts and moments
-- (Propulsion.xml, thrust and torque as in flight). Up is 1 with every rotor at full command, roll, pitch and
-- yaw are 0.5 at most, as in ArduPilot's own frames. Motor n drives the output with SERVO function 33 + n.
local rotors = {
  {0,  0.098286,  0.500000, -0.500000,  1.000000, -1.366025, -0.366025},
  {1, -0.500000,  0.098286,  0.500000, -1.000000,  0.366025, -1.366025},
  {2,  0.500000, -0.098286,  0.500000, -1.000000, -0.366025,  1.366025},
  {3, -0.098286, -0.500000, -0.500000,  1.000000,  1.366025,  0.366025},
  {4,  0.098286,  0.500000,  0.500000,  1.000000,  1.366025,  0.366025},
  {5, -0.500000,  0.098286, -0.500000, -1.000000, -0.366025,  1.366025},
  {6,  0.500000, -0.098286, -0.500000, -1.000000,  0.366025, -1.366025},
  {7, -0.098286, -0.500000,  0.500000,  1.000000, -1.366025, -0.366025},
}
for _, r in ipairs(rotors) do
  Motors_6DoF:add_motor(r[1], r[2], r[3], r[4], r[5], r[6], r[7], true, r[1] + 1)
end
assert(Motors_6DoF:init(#rotors), 'Omnicopter: matrix init failed')
motors:set_frame_string('Omnicopter')

local STABILIZE, ACRO, RTL, LAND = 0, 1, 6, 9 -- ArduCopter/mode.h
local LEVELS = {[STABILIZE] = true, [RTL] = true, [LAND] = true}
local PITCH_LIMIT_DEG = 80 -- roll and yaw run together at 90
local PERIOD_MS = 20
local LIES_AFTER_TICKS = 50 -- a second; with the next two: chosen
local THROTTLE_DOWN, STILL_M_S = -0.95, 0.1
local throttle = rc:get_channel(3) -- RCMAP_THROTTLE's default
local last_mode, was_armed, still_ticks = nil, false, 0

local function keep_attitude()
  local pitch = math.deg(ahrs:get_pitch_rad())
  pitch = math.max(-PITCH_LIMIT_DEG, math.min(PITCH_LIMIT_DEG, pitch))
  attitude_control:set_offset_roll_pitch(math.deg(ahrs:get_roll_rad()), pitch)
end

function update()
  local mode, armed = vehicle:get_mode(), arming:is_armed()
  local lies = mode == STABILIZE and still_ticks >= LIES_AFTER_TICKS -- on the ground: it takes off as it lies
  if mode ~= last_mode and LEVELS[mode] and not lies then
    attitude_control:set_offset_roll_pitch(0, 0)
  elseif armed and (not was_armed or (last_mode == ACRO and mode ~= ACRO)) then
    keep_attitude()
  end
  -- Throttle down and still: it has come down on a face and must not push against the ground for another attitude.
  local velocity = ahrs:get_velocity_NED()
  local still = mode == last_mode and armed and throttle:norm_input() < THROTTLE_DOWN and velocity and velocity:length() < STILL_M_S
  still_ticks = still and still_ticks + 1 or 0
  if still_ticks == LIES_AFTER_TICKS then
    keep_attitude()
  end
  last_mode, was_armed = mode, armed
  return update, PERIOD_MS
end

return update()
