-- SUAS güvenlik kuralı: yer istasyonu bağlantısı 90 sn koparsa uçuşu sonlandır (multikopterde gaz kapalı).
-- 15 sn'deki eve dönüş FS_GCS_TIMEOUT ile yapılır.
local SINIR_MS = 90000
local function guncelle()
  local son = gcs:last_seen()
  if arming:is_armed() and son > uint32_t(0) and (millis() - son) > uint32_t(SINIR_MS) then
    gcs:send_text(0, "Baglanti 90 sn yok: ucus sonlandirildi")
    arming:disarm()
  end
  return guncelle, 200
end
return guncelle, 1000
