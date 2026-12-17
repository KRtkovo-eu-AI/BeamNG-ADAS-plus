angular.module('beamng.apps')
.directive('parallelParkDebugApp', [function () {
  return {
    templateUrl: '/ui/modules/apps/parallelParkDebugApp/app.html',
    replace: true,
    restrict: 'EA',
    scope: true,
    controller: ['$scope', '$element', function ($scope, $element) {
      var vm = this;
      var canvas = $element.find('canvas')[0];
      var ctx = canvas.getContext('2d');

      vm.stateText = 'Park Assist: Off';
      vm.spotKind = '—';
      vm.gapLen = '—';
      vm.clearFront = '—';
      vm.clearRear = '—';
      vm.lonErr = '—';
      vm.latErr = '—';
      vm.headingErr = '—';
      vm.speedKmh = '—';
      vm.targetSpeed = '—';
      vm.steer = '—';
      vm.gearText = '—';
      vm.arcLeft = '—';

      var data = null;

      function fmt(v, digits, suffix) {
        if (typeof v !== 'number' || !isFinite(v)) return '—';
        return v.toFixed(digits === undefined ? 2 : digits) + (suffix || '');
      }

      function draw() {
        var w = _cssView.width, h = _cssView.height;
        if (w < 32 || h < 32) return;
        ctx.fillStyle = '#0d1013';
        ctx.fillRect(0, 0, w, h);
        if (!data) {
          ctx.fillStyle = 'rgba(255,255,255,0.55)';
          ctx.font = '12px Arial, sans-serif';
          ctx.textAlign = 'center';
          ctx.fillText('No park data', w / 2, h / 2);
          return;
        }

        var nums = data.nums || {};
        var parked = data.parked || [];
        var spots = data.spots || [];
        var arc = data.arc || [];

        // ---- collect world points for auto-fit bounds ----
        var pts = [];
        function addPt(x, y) { if (typeof x === 'number' && typeof y === 'number') pts.push({ x: x, y: y }); }
        addPt(nums.egoX, nums.egoY);
        if (data.finalPose) addPt(data.finalPose.x, data.finalPose.y);
        if (data.stagePose) addPt(data.stagePose.x, data.stagePose.y);
        if (data.gap) { addPt(data.gap.startX, data.gap.startY); addPt(data.gap.endX, data.gap.endY); addPt(data.gap.centerX, data.gap.centerY); }
        var i;
        for (i = 0; i < arc.length; i++) addPt(arc[i].x, arc[i].y);
        for (i = 0; i < spots.length; i++) {
          var stall = spots[i];
          if (typeof stall.wx !== 'number') continue;
          var sh = stall.heading || 0, sl = (stall.len || 5) / 2, sw = (stall.wid || 2.4) / 2;
          var scs = Math.cos(sh), ssn = Math.sin(sh);
          var stallCorners = [[sl, sw], [sl, -sw], [-sl, -sw], [-sl, sw]];
          for (var sk = 0; sk < stallCorners.length; sk++) {
            addPt(stall.wx + stallCorners[sk][0] * scs - stallCorners[sk][1] * ssn,
                  stall.wy + stallCorners[sk][0] * ssn + stallCorners[sk][1] * scs);
          }
        }
        for (i = 0; i < parked.length; i++) {
          var c = parked[i];
          if (typeof c.wx !== 'number') continue;
          var ch = c.heading || 0, cl = (c.len || 4) / 2, cw = (c.wid || 1.8) / 2;
          var cs = Math.cos(ch), sn = Math.sin(ch);
          var corners = [[cl, cw], [cl, -cw], [-cl, -cw], [-cl, cw]];
          for (var k = 0; k < corners.length; k++) {
            addPt(c.wx + corners[k][0] * cs - corners[k][1] * sn,
                  c.wy + corners[k][0] * sn + corners[k][1] * cs);
          }
        }
        if (!pts.length) {
          ctx.fillStyle = 'rgba(255,255,255,0.55)';
          ctx.font = '12px Arial, sans-serif';
          ctx.textAlign = 'center';
          ctx.fillText(data.status || 'No park data yet', w / 2, h / 2);
          return;
        }
        var minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
        for (i = 0; i < pts.length; i++) {
          minX = Math.min(minX, pts[i].x); maxX = Math.max(maxX, pts[i].x);
          minY = Math.min(minY, pts[i].y); maxY = Math.max(maxY, pts[i].y);
        }
        var spanX = Math.max(maxX - minX, 6), spanY = Math.max(maxY - minY, 6);
        var pad = 1.2;
        var scale = Math.min(w / (spanX + pad * 2), h / (spanY + pad * 2));
        var cx = (minX + maxX) / 2, cy = (minY + maxY) / 2;
        function S(x, y) { return { x: w / 2 + (x - cx) * scale, y: h / 2 - (y - cy) * scale }; }

        // ---- marked stalls ----
        for (i = 0; i < spots.length; i++) {
          var stallDraw = spots[i];
          if (typeof stallDraw.wx !== 'number') continue;
          var stallPt = S(stallDraw.wx, stallDraw.wy);
          ctx.save();
          ctx.translate(stallPt.x, stallPt.y);
          ctx.rotate(-(stallDraw.heading || 0));
          var stallL = (stallDraw.len || 5) * scale, stallW = (stallDraw.wid || 2.4) * scale;
          ctx.fillStyle = stallDraw.free ? 'rgba(60,220,90,0.18)' : 'rgba(220,80,80,0.16)';
          ctx.strokeStyle = stallDraw.free ? 'rgba(60,220,90,0.9)' : 'rgba(220,80,80,0.75)';
          ctx.lineWidth = 1.5;
          ctx.fillRect(-stallL / 2, -stallW / 2, stallL, stallW);
          ctx.strokeRect(-stallL / 2, -stallW / 2, stallL, stallW);
          ctx.restore();
        }

        // ---- gap highlight ----
        if (data.gap) {
          var gs = S(data.gap.startX, data.gap.startY);
          var ge = S(data.gap.endX, data.gap.endY);
          ctx.strokeStyle = 'rgba(60,220,90,0.9)';
          ctx.lineWidth = Math.max(3, scale * 1.6);
          ctx.beginPath();
          ctx.moveTo(gs.x, gs.y);
          ctx.lineTo(ge.x, ge.y);
          ctx.stroke();
          var gc = S(data.gap.centerX, data.gap.centerY);
          ctx.fillStyle = 'rgba(60,220,90,0.95)';
          ctx.font = 'bold ' + Math.max(10, Math.min(14, scale * 0.55)) + 'px Arial, sans-serif';
          ctx.textAlign = 'center';
          ctx.fillText('GAP ' + fmt(data.gap.gapLen, 1, ' m'), gc.x, gc.y - 6);
        }

        // ---- planned reverse arc ----
        if (arc.length > 1) {
          ctx.strokeStyle = 'rgba(66,165,245,0.85)';
          ctx.lineWidth = 2;
          ctx.setLineDash([5, 4]);
          ctx.beginPath();
          for (i = 0; i < arc.length; i++) {
            var ap = S(arc[i].x, arc[i].y);
            if (i === 0) ctx.moveTo(ap.x, ap.y); else ctx.lineTo(ap.x, ap.y);
          }
          ctx.stroke();
          ctx.setLineDash([]);
        }

        // ---- parked cars ----
        for (i = 0; i < parked.length; i++) {
          var car = parked[i];
          if (typeof car.wx !== 'number') continue;
          var csp = S(car.wx, car.wy);
          ctx.save();
          ctx.translate(csp.x, csp.y);
          ctx.rotate(-(car.heading || 0));
          var cw2 = (car.len || 4) * scale, ch2 = (car.wid || 1.8) * scale;
          ctx.fillStyle = 'rgba(120,140,170,0.75)';
          ctx.fillRect(-cw2 / 2, -ch2 / 2, cw2, ch2);
          ctx.strokeStyle = 'rgba(220,235,255,0.8)';
          ctx.lineWidth = 1;
          ctx.strokeRect(-cw2 / 2, -ch2 / 2, cw2, ch2);
          ctx.restore();
        }

        // ---- stage / final markers ----
        function marker(pose, color, label) {
          if (!pose) return;
          var p = S(pose.x, pose.y);
          ctx.strokeStyle = color;
          ctx.lineWidth = 2;
          ctx.beginPath();
          ctx.moveTo(p.x - 6, p.y - 6); ctx.lineTo(p.x + 6, p.y + 6);
          ctx.moveTo(p.x + 6, p.y - 6); ctx.lineTo(p.x - 6, p.y + 6);
          ctx.stroke();
          ctx.fillStyle = color;
          ctx.font = '10px Arial, sans-serif';
          ctx.textAlign = 'center';
          ctx.fillText(label, p.x, p.y - 9);
        }
        marker(data.stagePose, 'rgba(255,170,40,0.95)', 'STAGE');
        marker(data.finalPose, 'rgba(60,220,90,0.95)', 'FINAL');

        // ---- ego vehicle ----
        if (typeof nums.egoX === 'number') {
          var ep = S(nums.egoX, nums.egoY);
          var eh = (nums.headingDeg || 0) * Math.PI / 180;
          ctx.save();
          ctx.translate(ep.x, ep.y);
          ctx.rotate(-eh);
          var ew = (nums.egoLen || 4.4) * scale, eh2 = (nums.egoWid || 1.8) * scale;
          ctx.fillStyle = 'rgba(255,255,255,0.9)';
          ctx.fillRect(-ew / 2, -eh2 / 2, ew, eh2);
          ctx.fillStyle = 'rgba(60,180,255,0.9)';
          ctx.fillRect(ew * 0.18, -eh2 * 0.35, ew * 0.22, eh2 * 0.7); // windshield/front hint
          ctx.restore();
          // heading tick
          var hx = ep.x + Math.cos(eh) * scale * 3, hy = ep.y - Math.sin(eh) * scale * 3;
          ctx.strokeStyle = 'rgba(255,255,255,0.7)';
          ctx.lineWidth = 1.5;
          ctx.beginPath();
          ctx.moveTo(ep.x, ep.y);
          ctx.lineTo(hx, hy);
          ctx.stroke();
        }
      }

      function onData(result) {
        $scope.$evalAsync(function () {
          try {
            var d = typeof result === 'string' ? JSON.parse(result) : result;
            if (!d || typeof d !== 'object') return;
            data = d;
            var nums = d.nums || {};
            vm.stateText = d.status || ('Park: ' + (d.state || 'idle'));
            vm.spotKind = d.parkType || (d.spots && d.spots.length ? (d.spots.length + ' marked') : '—');
            var gap = d.gap || {};
            vm.gapLen = fmt(gap.gapLen !== undefined ? gap.gapLen : nums.gapLen, 1, ' m');
            vm.clearFront = fmt(nums.frontClear, 2, ' m');
            vm.clearRear = fmt(nums.rearClear, 2, ' m');
            vm.lonErr = fmt(nums.lonErr, 2);
            vm.latErr = fmt(nums.latErr, 2);
            vm.headingErr = fmt(nums.headingErrDeg, 1, '°');
            vm.speedKmh = fmt((nums.speedMs || 0) * 3.6, 0);
            vm.targetSpeed = fmt((d.targetSpeed || 0) * 3.6, 0, ' km/h');
            vm.steer = fmt(d.steer, 2);
            vm.gearText = d.gear < 0 ? 'R' : (d.gear > 0 ? ('D' + d.gear) : 'N');
            vm.arcLeft = fmt(nums.arcRemaining !== undefined ? nums.arcRemaining : (d.nums && d.nums.arcRemaining), 1, ' m');
            if (vm.arcLeft === '—' && typeof nums.distStage === 'number') vm.arcLeft = fmt(nums.distStage, 1, ' m');
            draw();
          } catch (e) { /* ignore */ }
        });
      }

      function safeOnData(result) {
        if (result && typeof result === 'string' && result.indexOf('error') >= 0) return;
        if (result) onData(result);
      }

      var pollTimer = null;
      var probeTimer = setInterval(function () {
        bngApi.engineLua('(extensions.driver_assistance_angelo234 or {}).getParkAssistData ~= nil', function (present) {
          if (present === true && !pollTimer) {
            clearInterval(probeTimer);
            probeTimer = null;
            pollTimer = setInterval(function () {
              bngApi.engineLua('extensions.driver_assistance_angelo234.getParkAssistData()', safeOnData);
            }, 120);
            bngApi.engineLua('extensions.driver_assistance_angelo234.getParkAssistData()', safeOnData);
          }
        });
      }, 1000);

      var _bgTimer = setInterval(function () {
        if (_cssView.width > 0 && _cssView.height > 0) draw();
      }, 300);

      var _cssView = { width: 0, height: 0 };
      var _syncW = -1, _syncH = -1, _resizeTimer = null, _debounce = null, _observer = null;

      function syncCanvasSize() {
        if (!canvas) return _cssView;
        var cssW = canvas.clientWidth, cssH = canvas.clientHeight;
        if (!cssW || !cssH || cssW < 32 || cssH < 32) {
          ctx.setTransform(1, 0, 0, 1, 0, 0);
          _cssView.width = 0; _cssView.height = 0;
          return _cssView;
        }
        var dpr = (typeof window !== 'undefined' && window.devicePixelRatio) ? window.devicePixelRatio : 1;
        var pxW = Math.min(Math.round(cssW * dpr), 4096);
        var pxH = Math.min(Math.round(cssH * dpr), 4096);
        if (pxW !== _syncW || pxH !== _syncH) {
          _syncW = pxW; _syncH = pxH;
          canvas.width = pxW; canvas.height = pxH;
        }
        ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        _cssView.width = cssW; _cssView.height = cssH;
        return _cssView;
      }

      function resize() {
        var view = syncCanvasSize();
        if (view.width > 0 && view.height > 0) draw();
        else if (!_resizeTimer) {
          _resizeTimer = setTimeout(function () { _resizeTimer = null; resize(); }, 300);
        }
      }

      if (window.ResizeObserver) {
        _observer = new ResizeObserver(function () {
          if (_debounce) clearTimeout(_debounce);
          _debounce = setTimeout(resize, 50);
        });
        _observer.observe(canvas);
      }
      window.addEventListener('resize', resize);
      setTimeout(resize, 100);

      $scope.$on('$destroy', function () {
        if (probeTimer) clearInterval(probeTimer);
        if (pollTimer) clearInterval(pollTimer);
        clearInterval(_bgTimer);
        if (_resizeTimer) clearTimeout(_resizeTimer);
        if (_debounce) clearTimeout(_debounce);
        if (_observer && _observer.disconnect) _observer.disconnect();
        window.removeEventListener('resize', resize);
      });
    }],
    controllerAs: 'vm'
  };
}]);
