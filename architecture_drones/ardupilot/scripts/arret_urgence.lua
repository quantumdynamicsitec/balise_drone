-- arret_urgence.lua : epreuve 3 du reglement (arret des moteurs en moins d'une seconde ; profondeur a cabrer vers le bas).
-- NON ESSAYE : aucun controleur de vol ni simulateur n'a ete disponible. A essayer sur banc, helices DEMONTEES.
-- A copier sur la carte SD dans APM/scripts/ ; demande SCR_ENABLE 1 et un micrologiciel contenant les scripts Lua
-- (a verifier : la page ArduPilot de la SpeedyBee F405 Wing dit que son micrologiciel n'a pas toutes les fonctions).
-- Ce script n'emet rien par radio.
--
-- Deux declencheurs :
--   1. perte de commande valide pendant plus de LOSS_MS (emetteur eteint) ;
--   2. interrupteur d'arret d'urgence (RCx_OPTION 31) a l'etat haut.
-- Action : sortie moteur au minimum et profondeur a la valeur « piquer ». Les ordres sont renouvelles toutes les UPDATE_MS
-- avec une duree de validite courte, pour que le pilote automatique reprenne la main des que la condition disparait.

local LOSS_MS        = 400     -- delai avant action apres perte de commande (a regler apres mesure du delai du recepteur)
local UPDATE_MS      = 20
local HOLD_MS        = 100     -- duree de validite de chaque ordre
local ELEV_DOWN_PWM  = 1000    -- A VERIFIER SUR BANC : valeur qui fait piquer la profondeur (1000 ou 2000 selon SERVOn_REVERSED)
local ESTOP_AUX_FUNC = 31      -- arret d'urgence des moteurs

local FUNC_THROTTLE  = 70
local FUNC_ELEVATOR  = 19

local last_ok = millis()
local active = false

local function apply()
  local thr = SRV_Channels:find_channel(FUNC_THROTTLE)
  local ele = SRV_Channels:find_channel(FUNC_ELEVATOR)
  if thr then
    SRV_Channels:set_output_pwm_chan_timeout(thr, 1000, HOLD_MS)   -- 1000 : minimum ; verifier SERVOn_MIN de la sortie moteur
  end
  if ele then
    SRV_Channels:set_output_pwm_chan_timeout(ele, ELEV_DOWN_PWM, HOLD_MS)
  end
end

function update()
  local now = millis()
  if rc:has_valid_input() then last_ok = now end
  local lost = (now - last_ok):toint() > LOSS_MS
  local estop = false
  local pos = rc:get_aux_cached(ESTOP_AUX_FUNC)
  if pos ~= nil and pos == 2 then estop = true end
  if lost or estop then
    if not active then
      gcs:send_text(0, lost and "ARRET URGENCE : perte de commande" or "ARRET URGENCE : interrupteur")
    end
    active = true
    apply()
  else
    active = false
  end
  return update, UPDATE_MS
end

return update, UPDATE_MS
