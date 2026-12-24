-- Yalnızca simülasyon: QGC haritasında drone saniyede 4 yerine 20 kez yer değiştirsin, takılarak ilerlemesin.
local function guncelle()
  gcs:set_message_interval(1, 33, 50000)   -- GLOBAL_POSITION_INT, SERIAL1 (QGC)
  gcs:set_message_interval(1, 30, 50000)   -- ATTITUDE
  return guncelle, 3000                    -- QGC bağlanınca kendi hızını yazar; yinelenir
end
return guncelle, 3000
