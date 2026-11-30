--Constant Initialization--
local LOOP_MS = 100
local MODE_AUTO = 3
local MODE_GUIDED = 4
local MODE_RTL = 6
local MODE_LAND = 9
local ROT_DOWN = 25
local RNG_GOOD = 4

local KP_XY = 0.8       -- Proportional horizontal position gain (1/s)
local MAX_VXY = 1.5     -- Max horizontal correction velocity (m/s)

local STATE = {
    PRECHECK = "PRECHECK",
    TAKEOFF = "TAKEOFF",
    HOLD = "HOLD",
    DESCENT = "DESCENT",
    TOUCHDOWN = "TOUCHDOWN",
    ABORT = "ABORT"
}

--Params--
local PARAM_KEY = 78
local PARAM_PREFIX = "PLL_"
assert(param:add_table(PARAM_KEY, PARAM_PREFIX, 10), "add_table failed")
-- Register a PLL_ param and return its handle
local function bind_param(idx, name, default)
    assert(param:add_param(PARAM_KEY, idx, name, default), "add_param ".. name .. " failed")
    return Parameter(PARAM_PREFIX .. name)
end

local params = {
    enable   = bind_param(1, "ENABLE", 1),
    to_alt_m = bind_param(2, "TO_ALT_M", 10.0),
    hold_s = bind_param(3, "HOLD_S", 3.0),
    desc_vz = bind_param(4, "DESC_VZ", 0.8),
    flare_m = bind_param(5, "FLARE_M", 2.0),
    flare_vz = bind_param(6, "FLARE_VZ", 0.3),
    max_drift = bind_param(7, "MAX_DRIFT", 1.5),
    max_tilt = bind_param(8, "MAX_TILT", 25.0),
    sens_tmo = bind_param(9, "SENS_TMO", 500),
    src_diff = bind_param(10, "SRC_DIFF", 1.5)
}

local scr_user1 = Parameter("SCR_USER1")
local scr_user2 = Parameter("SCR_USER2")

local function clamp(val, lo, hi)
    if val < lo then return lo end
    if val > hi then return hi end
    return val
end

--State Vars + Trans Helper --
local state = STATE.PRECHECK
local state_enter_ms = millis()
local last_log_ms = millis()
local settle_start_ms = nil
local td_logged = false
local last_ekf_ms = millis()
local last_rng_ms = millis()
local rng_seen = false
local target_n = 0.0
local target_e = 0.0
local abort_reason = nil

local function set_state(new_state, reason)
    if new_state == state then
        return
    end
    local prev = state
    state = new_state
    state_enter_ms = millis()
    settle_start_ms = nil
    if new_state == STATE.ABORT then
        abort_reason = reason
        gcs:send_text(3, "PLL-ABORT: ".. (reason or "unknown"))

        local passive = (reason == "PILOT_OVERRIDE") or (reason == "DISARMED") or (reason == "DISABLED")
        if not passive then
            local alt_m = 0.0
            local ned = ahrs:get_relative_position_NED_origin()
            if ned then alt_m = -ned:z() end

            if ahrs:healthy() and ahrs:home_is_set() and alt_m > 4.0 then
                vehicle:set_mode(MODE_RTL)
            else
                vehicle:set_mode(MODE_LAND)
            end
        end
    end
    gcs:send_text(6, string.format("PLL: %s -> %s (%s)", prev, state, reason or "none"))
end

--Main Update Loop--
local function update()
    -- Master enable check
    if params.enable:get() == 0 then
        if state ~= STATE.PRECHECK and state ~= STATE.TOUCHDOWN and state ~= STATE.ABORT then
            set_state(STATE.ABORT, "DISABLED")
        end
        return update, LOOP_MS
    end

    local now_ms = millis()
    local elapsed_ms = (now_ms - state_enter_ms):tofloat()

    -- Update sensor freshness every tick
    local ekf_ok  = ahrs:healthy()
    local ned_now = ahrs:get_relative_position_NED_origin()
    local ekf_alt = nil
    if ekf_ok and ned_now then
        last_ekf_ms = now_ms
        ekf_alt = -ned_now:z()
    end

    local rng_alt = nil
    if rangefinder:has_data_orient(ROT_DOWN) and rangefinder:status_orient(ROT_DOWN) == RNG_GOOD then
        last_rng_ms = now_ms
        rng_seen = true
        rng_alt = rangefinder:distance_orient(ROT_DOWN)
    end

    -- Safety / override check (runs before state logic)
    if state ~= STATE.PRECHECK and state ~= STATE.TOUCHDOWN and state ~= STATE.ABORT then
        if vehicle:get_mode() ~= MODE_GUIDED then
            set_state(STATE.ABORT, "PILOT_OVERRIDE")
            return update, LOOP_MS
        elseif not arming:is_armed() then
            set_state(STATE.ABORT, "DISARMED")
            return update, LOOP_MS
        end

        -- 1. Stale EKF guard
        if (now_ms - last_ekf_ms):tofloat() > params.sens_tmo:get() then
            set_state(STATE.ABORT, "ABORT_EKF_STALE")
            return update, LOOP_MS
        end

        -- 2. Stale rangefinder guard (arm timeout clock only inside 0.4 m < ekf_alt <= 5.0 m DESCENT)
        if state == STATE.DESCENT and rng_seen and ekf_alt and ekf_alt > 0.4 and ekf_alt <= 5.0 then
            if (now_ms - last_rng_ms):tofloat() > params.sens_tmo:get() then
                set_state(STATE.ABORT, "ABORT_RNG_TIMEOUT")
                return update, LOOP_MS
            end
        else
            last_rng_ms = now_ms
        end

        -- 3. EKF vs rangefinder divergence guard (during DESCENT)
        if state == STATE.DESCENT and ekf_alt and rng_alt then
            if math.abs(ekf_alt - rng_alt) > params.src_diff:get() then
                set_state(STATE.ABORT, "ABORT_ALT_DIVERGENCE")
                return update, LOOP_MS
            end
        end

        -- 4. Excessive tilt guard (roll or pitch > max_tilt deg)
        local roll_deg  = math.deg(math.abs(ahrs:get_roll_rad()))
        local pitch_deg = math.deg(math.abs(ahrs:get_pitch_rad()))
        if roll_deg > params.max_tilt:get() or pitch_deg > params.max_tilt:get() then
            set_state(STATE.ABORT, "ABORT_TILT")
            return update, LOOP_MS
        end

        -- 5. Horizontal drift guard (during HOLD or DESCENT)
        if (state == STATE.HOLD or state == STATE.DESCENT) and ned_now then
            local dn = ned_now:x() - target_n
            local de = ned_now:y() - target_e
            local drift_m = math.sqrt(dn * dn + de * de)
            if drift_m > params.max_drift:get() then
                set_state(STATE.ABORT, "ABORT_DRIFT")
                return update, LOOP_MS
            end
        end
    end

    -- State machine dispatch
    if state == STATE.PRECHECK then
        if ekf_ok and gps:status(0) >= 3 and arming:is_armed() then
            local mode = vehicle:get_mode()
            if mode == MODE_GUIDED and not vehicle:get_likely_flying() then
                local ok = vehicle:start_takeoff(params.to_alt_m:get())
                if not ok then
                    set_state(STATE.ABORT, "TAKEOFF_REJECTED")
                else
                    if ned_now then
                        target_n = ned_now:x()
                        target_e = ned_now:y()
                    end
                    last_ekf_ms = now_ms
                    last_rng_ms = now_ms
                    set_state(STATE.TAKEOFF, "takeoff_started")
                end
            elseif mode == MODE_AUTO and vehicle:get_likely_flying() and ned_now and ekf_alt and ekf_alt > 1.5 then
                local pad_n = scr_user1:get() or 0.0
                local pad_e = scr_user2:get() or 0.0
                local dn = pad_n - ned_now:x()
                local de = pad_e - ned_now:y()
                local dist_m = math.sqrt(dn * dn + de * de)
                local handover_gate_m = params.max_drift:get() * 0.8

                if dist_m <= handover_gate_m then
                    if vehicle:set_mode(MODE_GUIDED) then
                        target_n = pad_n
                        target_e = pad_e
                        last_ekf_ms = now_ms
                        last_rng_ms = now_ms
                        set_state(STATE.HOLD, "auto_handover")
                        return update, LOOP_MS
                    end
                end
            end
        end

    elseif state == STATE.TAKEOFF then
        local vel = ahrs:get_velocity_NED()
        if ekf_ok and ned_now and vel then
            local alt_m = -ned_now:z()
            local vz    = vel:z()
            if math.abs(alt_m - params.to_alt_m:get()) < 0.5 and math.abs(vz) < 0.25 then
                if not settle_start_ms then
                    settle_start_ms = now_ms
                elseif (now_ms - settle_start_ms):tofloat() >= 1000 then
                    set_state(STATE.HOLD, "alt_reached")
                    return update, LOOP_MS
                end
            else
                settle_start_ms = nil
            end
        end
        if elapsed_ms > 30000 then
            set_state(STATE.ABORT, "TAKEOFF_TIMEOUT")
        end

    elseif state == STATE.HOLD then
        local vel = ahrs:get_velocity_NED()
        if ekf_ok and vel then
            local sway = math.sqrt(vel:x()^2 + vel:y()^2)
            if sway < 0.5 and elapsed_ms >= params.hold_s:get() * 1000 then
                set_state(STATE.DESCENT, "hold_done")
                return update, LOOP_MS
            end
        end
        if elapsed_ms > 20000 then
            set_state(STATE.ABORT, "HOLD_TIMEOUT")
        end

    elseif state == STATE.DESCENT then
        local vel = ahrs:get_velocity_NED()
        if ekf_ok and ned_now and vel then
            local agl_m = rng_alt or -ned_now:z()

            local vz_cmd = params.desc_vz:get()
            if agl_m <= params.flare_m:get() then
                vz_cmd = params.flare_vz:get()
            end

            local err_n = target_n - ned_now:x()
            local err_e = target_e - ned_now:y()
            local vx_cmd = clamp(err_n * KP_XY, -MAX_VXY, MAX_VXY)
            local vy_cmd = clamp(err_e * KP_XY, -MAX_VXY, MAX_VXY)

            local cmd = Vector3f()
            cmd:x(vx_cmd); cmd:y(vy_cmd); cmd:z(vz_cmd)
            vehicle:set_target_velocity_NED(cmd)

            if (agl_m <= 0.35 and math.abs(vel:z()) <= 0.20) or not vehicle:get_likely_flying() then
                if not settle_start_ms then
                    settle_start_ms = now_ms
                elseif (now_ms - settle_start_ms):tofloat() >= 800 then
                    set_state(STATE.TOUCHDOWN, "touchdown_confirmed")
                    vehicle:set_mode(MODE_LAND)
                    return update, LOOP_MS
                end
            else
                settle_start_ms = nil
            end
        end
        if elapsed_ms > 60000 then
            set_state(STATE.ABORT, "DESCENT_TIMEOUT")
        end

    elseif state == STATE.TOUCHDOWN then
        if not arming:is_armed() and not td_logged then
            td_logged = true
            gcs:send_text(6, "PLL: TOUCHDOWN complete and disarmed")
        end

    elseif state == STATE.ABORT then

    end

    if (now_ms - last_log_ms):tofloat() >= 2000 then
        last_log_ms = now_ms
        gcs:send_text(6, string.format("PLL: state=%s elapsed=%.1fs", state, elapsed_ms / 1000.0))
    end
    return update, LOOP_MS
end

return update, 1000