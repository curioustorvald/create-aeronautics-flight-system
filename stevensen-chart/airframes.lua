-- Print, as JSON, the figures the Stevensen Chart validates procedures against, read from each
-- FMS computer's own apconf.lua (the authority). lua airframes.lua <computer dir> ...
colours = setmetatable({}, {__index = function() return 1 end}); colors = colours
local function num(v) return type(v) == "number" and v or "null" end
local out = {}
for _, dir in ipairs(arg) do
  package.loaded.apconf = nil
  package.path = dir .. "/?.lua"
  local ok, C = pcall(require, "apconf")
  if ok and type(C) == "table" then
    local fam = (C.APNAV_PROTOCOL or ""):match("^(.-)_navap$") or dir
    local dc, lg, dep, proc, atc = C.DC or {}, C.LG or {}, C.DEP or {}, C.PROC or {}, C.ATC or {}
    out[#out + 1] = string.format(
      '{"dir":"%s","family":"%s","speed_full":%s,"bank":%s,"min_radius":%s,"leg_fit":%s,' ..
      '"appr_speed":%s,"ga_speed":%s,"gs_deg":%s,"vs_max":%s,"final_m":%s,"final_min":%s,' ..
      '"dep_speed":%s,"climb_vs":%s,"climb_grad":%s,"wide":%s,"prefer_pad":%s,"join_max_deg":%s}',
      dir, fam, num(C.SPEED_FULL), num(dc.MAX_BANK_DEG), num(dc.MIN_RADIUS), num(dc.LEG_FIT_FRACTION),
      num(lg.APPR_SPEED), num(lg.RWY_GA_SPEED), num(lg.RWY_GS_DEG), num(lg.RWY_VS_MAX),
      num(lg.RWY_FINAL_M), num(lg.RWY_FINAL_MIN), num(dep.SPEED), num(dep.CLIMB_VS),
      num(proc.CLIMB_GRAD), tostring(atc.WIDE == true), tostring(proc.PREFER_PAD == true),
      num(lg.APPR_JOIN_MAX_DEG))
  end
end
print("[" .. table.concat(out, ",") .. "]")
