// ADAS+ Reverse Camera — live rear view panel.
// Picture + guide lines are rendered by the lua/ge/extensions/adasReverseCam
// extension with ImGui (a RenderView texture drawn into this panel's
// rectangle); this app only reports the panel rectangle and steering.
// Camera logic adapted from the Backup Camera App by kangkang
// (https://www.beamng.com/resources/authors/kangkang.844165/, resource 40324).
angular.module('beamng.apps')
.directive('reverseCameraApp', ['$timeout', function ($timeout) {
  return {
    restrict: 'EA',
    scope: true,
    template:
      '<style>' +
      '.adasrc-wrap { display: none; width: 100%; height: 100%; box-sizing: border-box; }' +
      '.adasrc-wrap.on { display: block; }' +
      '.adasrc-panel { display: flex; flex-direction: column; width: 100%; height: 100%;' +
      '  padding: 5px; box-sizing: border-box; gap: 4px;' +
      '  background: rgba(8,12,18,.78); border: 1px solid rgba(130,170,225,.28);' +
      '  border-radius: 8px; }' +
      '.adasrc-head { display: flex; align-items: center; gap: 6px; min-height: 18px; }' +
      '.adasrc-title { color: #dbe7f5; font: 600 11px/1.4 Arial, sans-serif; letter-spacing: .4px;' +
      '  white-space: nowrap; }' +
      '.adasrc-dist { padding: 1px 6px; border-radius: 4px; background: rgba(6,10,16,.72);' +
      '  color: #ffe9a8; font: 600 10px/1.5 Arial, sans-serif; white-space: nowrap; }' +
      '.adasrc-hole { position: relative; overflow: hidden; flex: 1 1 auto; min-height: 0;' +
      '  border-radius: 5px; background: transparent; border: 1px solid rgba(255,255,255,.14); }' +
      '.adasrc-gear { min-width: 20px; text-align: center; padding: 1px 6px; border-radius: 4px;' +
      '  background: rgba(6,10,16,.78); color: #dbe7f5; font: 700 12px/1.5 Arial, sans-serif; }' +
      '.adasrc-gear.r { color: #7dff8a; }' +
      '</style>' +
      '<div class="adasrc-wrap on">' +
      '  <div class="adasrc-panel">' +
      '    <div class="adasrc-head">' +
      '      <span class="adasrc-gear" ng-class="{r: gearText === \'R\'}">{{ gearText || \'–\' }}</span>' +
      '      <span class="adasrc-title">Rear view</span>' +
      '      <span class="adasrc-dist" ng-show="rearText">{{ rearText }}</span>' +
      '    </div>' +
      '    <div class="adasrc-hole" id="adasRcHole"></div>' +
      '  </div>' +
      '</div>',
    link: function (scope, element) {
      scope.reversing = false;
      scope.rearText = '';
      scope.gearText = '';

      var el = element[0];
      var holeEl = null;
      var lastSent = null;
      var wasReverse = false;
      var lastSteerAt = 0;
      var observer = null;

      function lua(code) {
        try { bngApi.engineLua(code); } catch (e) {}
      }

      // CEF rects are CSS pixels; ImGui draws in framebuffer pixels. Scale
      // by (game resolution / CEF viewport) so the image lands on the panel.
      var scaleX = 1, scaleY = 1;
      function refreshScale() {
        try {
          bngApi.engineLua('extensions.adasReverseCam.getMainSize()', function (r) {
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

      function isReverse(es) {
        if (!es) return false;
        var g = es.gear;
        if (typeof g === 'string') {
          var s = g.trim().toUpperCase();
          if (s === 'R' || s === 'REV') return true;
        }
        if (typeof es.gearIndex === 'number' && es.gearIndex < 0) return true;
        return false;
      }

      function pushRect() {
        holeEl = holeEl || el.querySelector('#adasRcHole');
        if (!holeEl) return;
        var r = holeEl.getBoundingClientRect();
        if (r.width < 8 || r.height < 8) return;
        var L = Math.round(r.left * scaleX), T = Math.round(r.top * scaleY);
        var W = Math.round(r.width * scaleX), H = Math.round(r.height * scaleY);
        var key = [L, T, W, H].join(',');
        if (key === lastSent) return;
        lastSent = key;
        lua('extensions.adasReverseCam.show(' + L + ',' + T + ',' + W + ',' + H + ')');
      }

      function pushSteer(es) {
        var t = Date.now();
        if (t - lastSteerAt < 50) return;
        lastSteerAt = t;
        var v = (typeof es.steering_input === 'number') ? es.steering_input
              : (typeof es.steering === 'number' ? es.steering : null);
        if (v === null) return;
        lua('extensions.adasReverseCam.setSteer(' + Number(v).toFixed(3) + ')');
      }

      function gearLabel(es) {
        var g = es.gear;
        if (typeof g === 'string' && g.trim() !== '') return g.trim().toUpperCase();
        var idx = es.gearIndex;
        if (typeof idx === 'number') {
          if (idx < 0) return 'R';
          if (idx === 0) return 'N';
          return '' + idx;
        }
        return '';
      }

      function onStreams(streams) {
        if (!streams || !streams.electrics) return;
        var es = streams.electrics;
        var label = gearLabel(es);
        if (label !== scope.gearText) {
          scope.$evalAsync(function () { scope.gearText = label; });
        }
        var rev = isReverse(es);
        // Camera picture runs all the time while the app is placed; the GE
        // side draws guide lines/beeps only when gear says reverse.
        pushSteer(es);
        var gk = (typeof es.gear === 'string' ? es.gear : '') + '|' + (es.gearIndex || 0);
        if (gk !== scope._gearKey) {
          scope._gearKey = gk;
          lua('extensions.adasReverseCam.setGear("' + String(es.gear || '').replace(/"/g, '') + '",' + (es.gearIndex || 0) + ')');
        }
        pushRect();
        if (rev === wasReverse) return;
        wasReverse = rev;
        scope.$evalAsync(function () {
          scope.reversing = rev;
          if (!rev) scope.rearText = '';
        });
        if (rev) $timeout(function () { lastSent = null; pushRect(); }, 60);
      }

      scope.$on('streamsUpdate', function (e, data) { onStreams(data); });

      if (typeof StreamsManager !== 'undefined' && StreamsManager.add) {
        StreamsManager.add(['electrics']);
      }

      var timer = setInterval(pushRect, 700);
      var scaleTimer = setInterval(refreshScale, 5000);
      refreshScale();

      var distTimer = setInterval(function () {
        if (!scope.reversing) return;
        bngApi.engineLua('(extensions.driver_assistance_angelo234 or {}).getADASStatus ~= nil', function (present) {
          if (present !== true) return;
          bngApi.engineLua('extensions.driver_assistance_angelo234.getADASStatus()', function (result) {
            try {
              var st = typeof result === 'string' ? JSON.parse(result) : result;
              if (!st) return;
              var txt = '';
              if (typeof st.rear_dist_m === 'number') txt = 'rear ' + st.rear_dist_m.toFixed(1) + ' m';
              else if (st.rear_vehicle) txt = 'rear vehicle';
              if (txt !== scope.rearText) {
                scope.$evalAsync(function () { scope.rearText = txt; });
              }
            } catch (e) { /* ignore */ }
          });
        });
      }, 350);

      if (window.ResizeObserver) {
        observer = new ResizeObserver(function () {
          lastSent = null;
          pushRect();
        });
        $timeout(function () {
          holeEl = el.querySelector('#adasRcHole');
          if (holeEl) observer.observe(holeEl);
        }, 100);
      }

      scope.$on('$destroy', function () {
        if (timer) clearInterval(timer);
        if (scaleTimer) clearInterval(scaleTimer);
        if (distTimer) clearInterval(distTimer);
        if (observer) observer.disconnect();
        if (typeof StreamsManager !== 'undefined' && StreamsManager.remove) {
          try { StreamsManager.remove(['electrics']); } catch (e) {}
        }
        lua('extensions.adasReverseCam.hide()');
      });
    }
  };
}]);
