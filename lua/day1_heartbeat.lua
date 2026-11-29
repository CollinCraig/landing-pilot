local ROT_DOWN = 25
local LOOP_MS = 1000

local function update()
    local nowms = millis():toint()
    local vehmode = vehicle:get_mode()
    local alt_str = "nil"
    local rng_str = "nil"
    local ned = ahrs:get_relative_position_NED_origin()
    if ahrs:healthy() and ned then
        alt_str = string.format("%.2fm", -ned:z())
    end
    if rangefinder:has_data_orient(ROT_DOWN) then
        rng_str = string.format("%.2fm", rangefinder:distance_orient(ROT_DOWN))
    end
    local finalformat = string.format(
        "t=%dms mode=%d alt=%s rng=%s", 
        nowms, 
        vehmode, 
        alt_str, 
        rng_str
    )
    gcs:send_text(6, finalformat)
    return update, LOOP_MS
end

return update, LOOP_MS