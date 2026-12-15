-- This Source Code Form is subject to the terms of the bCDDL, v. 1.1.
-- If a copy of the bCDDL was not distributed with this
-- file, You can obtain one at http://beamng.com/bCDDL-1.1.txt

-- Declare manual unload mode before loading so the modmanager wrapper does
-- not warn ("Please make sure to call setExtensionUnloadMode(...)"), and so
-- the extension stays loaded across level/mode changes. The extension also
-- sets this itself in its onInit; this call covers the load moment.
if setExtensionUnloadMode then
  setExtensionUnloadMode('scripts/driver_assistance_angelo234/extension', "manual")
end

extensions.load('scripts/driver_assistance_angelo234/extension')

-- Integrated camera views (adapted from kangkang's Backup Camera App and
-- Surround View Camera mods -- see attribution headers in those files).
if setExtensionUnloadMode then
  setExtensionUnloadMode('adasTopCam', 'manual')
  setExtensionUnloadMode('adasReverseCam', 'manual')
end
pcall(function() extensions.load('adasTopCam') end)
pcall(function() extensions.load('adasReverseCam') end)