// ADAS+ Surround View — top-down camera panel (portrait).
// Picture + trajectory ribbon are rendered by the
// lua/ge/extensions/adasTopCam extension with ImGui; this app only
// reports the panel rectangle, steering/gear and zoom.
// Camera logic adapted from the Surround View Camera by kangkang
// (https://www.beamng.com/resources/authors/kangkang.844165/, resource 40325).
angular.module('beamng.apps')
.directive('surroundViewApp', ['$timeout', function ($timeout) {
  return {
    restrict: 'EA',
    scope: true,
    template:
      '<style>' +
      '.adassv-wrap { display: none; width: 100%; height: 100%; box-sizing: border-box; }' +
      '.adassv-wrap.on { display: block; }' +
      '.adassv-panel { display: flex; flex-direction: column; width: 100%; height: 100%;' +
      '  padding: 5px; box-sizing: border-box; gap: 4px;' +
      '  background: rgba(8,12,18,.78); border: 1px solid rgba(130,170,225,.28);' +
      '  border-radius: 8px; }' +
      '.adassv-head { display: flex; align-items: center; gap: 6px; min-height: 18px; }' +
      '.adassv-title { color: #dbe7f5; font: 600 11px/1.4 Arial, sans-serif; letter-spacing: .4px;' +
      '  white-space: nowrap; }' +
      '.adassv-chip { padding: 1px 6px; border-radius: 4px; background: rgba(6,10,16,.72);' +
      '  color: #9fd0ff; font: 600 10px/1.5 Arial, sans-serif; white-space: nowrap; }' +
      '.adassv-btn { padding: 1px 7px; border-radius: 4px; background: rgba(6,10,16,.72);' +
      '  color: #bfe0ff; font: 600 10px/1.5 Arial, sans-serif; cursor: pointer; user-select: none;' +
      '  border: 1px solid rgba(190,215,255,.25); }' +
      '.adassv-body { display: flex; flex: 1 1 auto; min-height: 0; gap: 4px; }' +
      '.adassv-hole { position: relative; overflow: hidden; flex: 1 1 auto; min-width: 0;' +
      '  border-radius: 5px; background: transparent; border: 1px solid rgba(255,255,255,.14); }' +
      '.adassv-zoom { position: relative; flex: 0 0 14px; border-radius: 4px; cursor: pointer;' +
      '  background: rgba(6,10,16,.62); border: 1px solid rgba(190,215,255,.22); overflow: hidden; }' +
      '.adassv-zoom-fill { position: absolute; left: 0; right: 0; bottom: 0;' +
      '  background: rgba(127,182,255,.45); pointer-events: none; }' +
      '.adassv-zoom-knob { position: absolute; left: -1px; right: -1px; height: 5px; margin-bottom: -2px;' +
      '  background: #cfe6ff; border-radius: 2px; pointer-events: none;' +
      '  box-shadow: 0 0 4px rgba(120,180,255,.8); }' +
      '</style>' +
      '<div class="adassv-wrap" ng-class="{on: active}">' +
      '  <div class="adassv-panel">' +
      '    <div class="adassv-head">' +
      '      <span class="adassv-title">Surround view</span>' +
      '      <span class="adassv-chip" ng-show="showZoomInfo">{{ zoomText }}</span>' +
      '      <span style="flex:1 1 auto"></span>' +
      '      <span class="adassv-btn" ng-click="togglePath()" title="Toggle trajectory path">{{ pathOn ? \'Path on\' : \'Path off\' }}</span>' +
      '    </div>' +
      '    <div class="adassv-body">' +
      '      <div class="adassv-hole" id="adasSvHole"></div>' +
      '      <div class="adassv-zoom" id="adasSvZoom" title="Zoom - camera height">' +
      '        <div class="adassv-zoom-fill" ng-style="{height: zoom + \'%\'}"></div>' +
      '        <div class="adassv-zoom-knob" ng-style="{bottom: zoom + \'%\'}"></div>' +
      '      </div>' +
      '    </div>' +
      '  </div>' +
      '</div>',
    link: function (scope, element) {
      scope.active = false;
      scope.pathOn = true;
      scope.zoom = 80;
      scope.zoomText = '';
      scope.showZoomInfo = false;

      var el = element[0];
      var holeEl = null;
      var zoomEl = null;
      var lastSent = null;
      var lastSteerAt = 0;
      var lastGear = null;
      var lastZoom = null;
      var zoomInfoTimer = null;
      var observer = null;

      function lua(code) {
        try { bngApi.engineLua(code); } catch (e) {}
      }

      // CEF rects are CSS pixels; ImGui draws in framebuffer pixels. Scale
      // by (game resolution / CEF viewport) so the image lands on the panel.
      var scaleX = 1, scaleY = 1;
      function refreshScale() {
        try {
          bngApi.engineLua('extensions.adasTopCam.getMainSize()', function (r) {
            try {
              var p = ('' + r).split(',');
              var gw = parseFloat(p[0]), gh = parseFloat(p[1]);
              if (gw > 0 && window.innerWidth > 0) scaleX = gw / window.innerWidth;
              if (gh > 0 && window.innerHeight > 0) scaleY = gh / window.innerHeight;
              lastSent = null;
              pushRect();
            } catch (e) { /* keep previous scale */ }
          });
        } catch (e) { /* extension not loaded yet */ }
      }

      function pushRect() {
        holeEl = holeEl || el.querySelector('#adasSvHole');
        if (!holeEl) return;
        var r = holeEl.getBoundingClientRect();
        if (r.width < 8 || r.height < 8) return;
        var L = Math.round(r.left * scaleX), T = Math.round(r.top * scaleY);
        var W = Math.round(r.width * scaleX), H = Math.round(r.height * scaleY);
        var key = [L, T, W, H].join(',');
        if (key === lastSent) return;
        lastSent = key;
        lua('extensions.adasTopCam.show(' + L + ',' + T + ',' + W + ',' + H + ')');
      }

      function setZoom(v) {
        v = Math.max(0, Math.min(100, Number(v) || 0));
        scope.$applyAsync(function () { scope.zoom = v; });
        var key = (v / 100).toFixed(3);
        if (key === lastZoom) return;
        lastZoom = key;
        lua('extensions.adasTopCam.setZoom(' + key + ')');
      }
      function zoomFromEvent(ev) {
        zoomEl = zoomEl || el.querySelector('#adasSvZoom');
        if (!zoomEl) return;
        var r = zoomEl.getBoundingClientRect();
        if (r.height < 4) return;
        setZoom(((r.bottom - ev.clientY) / r.height) * 100);
      }
      function bindZoom() {
        zoomEl = el.querySelector('#adasSvZoom');
        if (!zoomEl) return;
        var dragging = false;
        zoomEl.addEventListener('mousedown', function (ev) {
          dragging = true; ev.preventDefault(); ev.stopPropagation(); zoomFromEvent(ev);
        });
        window.addEventListener('mousemove', function (ev) { if (dragging) zoomFromEvent(ev); });
        window.addEventListener('mouseup', function () { dragging = false; });
      }

      function pushSteer(es) {
        var t = Date.now();
        if (t - lastSteerAt < 50) return;
        lastSteerAt = t;
        var v = (typeof es.steering_input === 'number') ? es.steering_input
              : (typeof es.steering === 'number' ? es.steering : null);
        if (v !== null) lua('extensions.adasTopCam.setSteer(' + Number(v).toFixed(3) + ')');
      }

      function pushGear(es) {
        var g = (typeof es.gear === 'string') ? es.gear : '';
        var idx = (typeof es.gearIndex === 'number') ? es.gearIndex : 0;
        var key = g + '|' + idx;
        if (key === lastGear) return;
        lastGear = key;
        lua('extensions.adasTopCam.setGear("' + g.replace(/"/g, '') + '",' + idx + ')');
      }

      var lastPath = null;
      function pushPathFlag() {
        var v = scope.pathOn ? 'true' : 'false';
        if (v === lastPath) return;
        lastPath = v;
        lua('extensions.adasTopCam.setPathEnabled(' + v + ')');
      }

      scope.togglePath = function () {
        scope.pathOn = !scope.pathOn;
        pushPathFlag();
      };

      var userSent = false;
      function tryUserActive() {
        // Always-on while placed in the UI: ask the GE side to activate
        // (userActive) once; a manual toggle-off afterwards is respected.
        if (userSent || scope.active) return;
        userSent = true;
        lua('extensions.adasTopCam.setUserActive(true)');
      }

      function onStreams(streams) {
        if (!streams || !streams.electrics) return;
        var es = streams.electrics;
        tryUserActive();
        pushSteer(es);
        pushGear(es);
        pushPathFlag();
        pushRect();
      }

      scope.$on('streamsUpdate', function (e, data) { onStreams(data); });

      scope.$on('adasTopCamZoom', function (e, d) {
        if (!d) return;
        var h = Number(d.h) || 0;
        scope.$applyAsync(function () {
          scope.zoomText = h.toFixed(1) + ' m';
          scope.showZoomInfo = true;
        });
        if (zoomInfoTimer) clearTimeout(zoomInfoTimer);
        zoomInfoTimer = setTimeout(function () {
          scope.$applyAsync(function () { scope.showZoomInfo = false; });
        }, 1400);
      });

      scope.$on('adasTopCamState', function (e, d) {
        var on = !!(d && d.active);
        scope.$evalAsync(function () { scope.active = on; });
        if (!on) { lastSent = null; }
        else {
          setZoom(scope.zoom);
          $timeout(function () { pushRect(); }, 60);
        }
      });

      if (typeof StreamsManager !== 'undefined' && StreamsManager.add) {
        StreamsManager.add(['electrics']);
      }

      if (window.ResizeObserver) {
        observer = new ResizeObserver(function () {
          lastSent = null;
          pushRect();
        });
        $timeout(function () {
          holeEl = el.querySelector('#adasSvHole');
          if (holeEl) observer.observe(holeEl);
        }, 100);
      }

      var timer = setInterval(function () { tryUserActive(); pushRect(); }, 700);
      var scaleTimer = setInterval(refreshScale, 5000);
      refreshScale();
      bindZoom();
      setZoom(scope.zoom);

      scope.$on('$destroy', function () {
        if (timer) clearInterval(timer);
        if (scaleTimer) clearInterval(scaleTimer);
        if (zoomInfoTimer) clearTimeout(zoomInfoTimer);
        if (observer) observer.disconnect();
        if (typeof StreamsManager !== 'undefined' && StreamsManager.remove) {
          try { StreamsManager.remove(['electrics']); } catch (e) {}
        }
        lua('extensions.adasTopCam.hide()');
      });
    }
  };
}]);
