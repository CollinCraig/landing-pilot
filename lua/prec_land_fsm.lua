--Constant Initialization--
local LOOP_MS = 100
local MODE_GUIDED = 4
local MODE_LAND = 9
local ROT_DOWN = 25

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
--making it easier here with this function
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

--State Vars + Trans Helper --
local state = STATE.PRECHECK
local state_enter_ms = millis()
local last_log_ms = millis()
local abort_reason = nil

local function set_state(new_state, reason)
    if new_state == state then
        return
    end
    local prev = state
    state = new_state
    state_enter_ms = millis()
    if new_state == STATE.ABORT then
        abort_reason = reason
        gcs:send_text(3, "PLL-ABORT: ".. (reason or "unknown"))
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

    local elapsed_ms = (millis() - state_enter_ms):tofloat()

    -- Safety / override check (runs before state logic)
    if state ~= STATE.PRECHECK and state ~= STATE.TOUCHDOWN and state ~= STATE.ABORT then
        if vehicle:get_mode() ~= MODE_GUIDED then
            set_state(STATE.ABORT, "PILOT_OVERRIDE")
            return update, LOOP_MS
        elseif not arming:is_armed() then
            set_state(STATE.ABORT, "DISARMED")
            return update, LOOP_MS
        end
    end

    -- State machine dispatch (dry-run stubs)
    if state == STATE.PRECHECK then
        if ahrs:healthy() and gps:status(0) >= 3 and arming:is_armed() and vehicle:get_mode() == MODE_GUIDED then
            set_state(STATE.TAKEOFF, "precheck_ok")
            gcs:send_text(6, string.format("PLL: DRY-RUN takeoff %.1fm", params.to_alt_m:get()))
        end

    elseif state == STATE.TAKEOFF then

    elseif state == STATE.HOLD then

    elseif state == STATE.DESCENT then

    elseif state == STATE.TOUCHDOWN then

    elseif state == STATE.ABORT then

    end
    if (millis() - last_log_ms):tofloat() >= 2000 then
        last_log_ms = millis()
        gcs:send_text(6, string.format("PLL: state=%s elapsed=%.1fs", state, elapsed_ms / 1000.0))
    end
    return update, LOOP_MS
end


return update, 1000