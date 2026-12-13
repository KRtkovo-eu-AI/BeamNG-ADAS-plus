angular.module('beamng.apps')
.directive('autopilotVisionApp', [function () {
  return {
    templateUrl: '/ui/modules/apps/autopilot_vision/app.html',
    replace: true,
    restrict: 'EA',
    scope: true,
    controller: ['$scope', '$element', function ($scope, $element) {
      var vm = this;
      var canvas = $element.find('canvas')[0];
      var ctx = canvas.getContext('2d');

      // State
      vm.speed = 0;
      vm.acc_active = false;
      vm.acc_set_speed = 0;
      vm.autopilot_active = false;
      vm.lane_centering_active = false;
      vm.speed_limit = null;
      vm.driving_profile = 'comfort';
      vm.following_time = 1.0;

      // Rendering constants
      var LOOKAHEAD = 60;
      var CAR_WIDTH = 1.8;
      var CAR_LENGTH = 4.5;
      var REFERENCE_WIDTH = 320; // design reference width for scale

      // Colors
      var COLOR_BG = '#0a0a0f';
      var COLOR_LANE_ACTIVE = 'rgba(60, 200, 80, 0.7)';
      var COLOR_LANE_IDLE = 'rgba(100, 100, 100, 0.4)';
      var COLOR_LANE_EDGE = 'rgba(180, 180, 200, 0.3)';
      var COLOR_CAR = 'rgba(255, 255, 255, 0.2)';
      var COLOR_VEHICLE_SAME = 'rgba(200, 50, 50, 0.6)';
      var COLOR_VEHICLE_ONCOMING = 'rgba(50, 100, 200, 0.5)';
      var COLOR_VEHICLE_OTHER = 'rgba(150, 100, 50, 0.4)';
      var COLOR_SPEED_LIMIT = '#ffffff';
      var COLOR_ACC_SET = 'rgba(60, 180, 255, 0.9)';
      var COLOR_ROAD_SURFACE = 'rgba(35, 38, 42, 0.85)';
      var COLOR_TERRAIN = 'rgba(25, 35, 20, 0.4)';
      var COLOR_CURB_LINE = 'rgba(200, 200, 200, 0.25)';
      var COLOR_OVERTAKE_PATH = 'rgba(60, 200, 80, 0.3)';
      var COLOR_OVERTAKE_ACTIVE = 'rgba(0, 200, 255, 0.4)';

      vm.autopilot_status_text = '';

      function updateStatusText() {
        if (vm.autopilot_active) {
          vm.autopilot_status_text = 'AUTOPILOT';
        } else if (vm.lane_centering_active) {
          vm.autopilot_status_text = 'LANE CENTERING';
        } else {
          vm.autopilot_status_text = 'STANDBY';
        }
      }

      // Perspective mapping — scale factors adapt to canvas width so the road
      // fills a consistent proportion of the view regardless of panel size.
      function worldToScreen(wx, wy, w, h, pxScale) {
        var s = (typeof pxScale === 'number' && isFinite(pxScale)) ? pxScale : 1;
        var vanishingY = h * 0.30;
        var bottomY = h * 0.92;
        var scaleBottom = 5.5 * s;
        var scaleTop = 0.8 * s;
        var t = wy / LOOKAHEAD;
        t = Math.max(0, Math.min(1, t));
        var y = bottomY - (bottomY - vanishingY) * t;
        var scale = scaleBottom + (scaleTop - scaleBottom) * t;
        var x = w / 2 + wx * scale;
        return { x: x, y: y };
      }

      // Draw a lane line by converting world coords to screen
      function drawLaneLine(xWorld, yStart, yEnd, color, lineWidth, dashed, w, h, pxScale) {
        var p1 = worldToScreen(xWorld, yStart, w, h, pxScale);
        var p2 = worldToScreen(xWorld, yEnd, w, h, pxScale);
        ctx.strokeStyle = color;
        ctx.lineWidth = lineWidth || 2.5;
        ctx.setLineDash(dashed ? [5, 8] : []);
        ctx.beginPath();
        ctx.moveTo(p1.x, p1.y);
        ctx.lineTo(p2.x, p2.y);
        ctx.stroke();
        ctx.setLineDash([]);
      }

      // Draw road surface with terrain shoulders
      function drawRoadSurface(leftEdge, rightEdge, w, h, pxScale) {
        var bl = worldToScreen(leftEdge, 0, w, h, pxScale);
        var br = worldToScreen(rightEdge, 0, w, h, pxScale);
        var tl = worldToScreen(leftEdge, LOOKAHEAD, w, h, pxScale);
        var tr = worldToScreen(rightEdge, LOOKAHEAD, w, h, pxScale);

        ctx.fillStyle = COLOR_ROAD_SURFACE;
        ctx.beginPath();
        ctx.moveTo(bl.x, bl.y);
        ctx.lineTo(br.x, br.y);
        ctx.lineTo(tr.x, tr.y);
        ctx.lineTo(tl.x, tl.y);
        ctx.closePath();
        ctx.fill();

        // Terrain shoulders
        var shoulder = 3.0;
        ctx.fillStyle = COLOR_TERRAIN;
        var tbl = worldToScreen(leftEdge - shoulder, 0, w, h, pxScale);
        var ttl = worldToScreen(leftEdge - shoulder, LOOKAHEAD, w, h, pxScale);
        ctx.beginPath();
        ctx.moveTo(bl.x, bl.y);
        ctx.lineTo(tbl.x, tbl.y);
        ctx.lineTo(ttl.x, ttl.y);
        ctx.lineTo(tl.x, tl.y);
        ctx.closePath();
        ctx.fill();

        var tbr = worldToScreen(rightEdge + shoulder, 0, w, h, pxScale);
        var ttr = worldToScreen(rightEdge + shoulder, LOOKAHEAD, w, h, pxScale);
        ctx.beginPath();
        ctx.moveTo(br.x, br.y);
        ctx.lineTo(tbr.x, tbr.y);
        ctx.lineTo(ttr.x, ttr.y);
        ctx.lineTo(tr.x, tr.y);
        ctx.closePath();
        ctx.fill();
      }

      // Draw road preview waypoints (curvature indicator)
      function drawRoadPreview(preview, w, h, pxScale) {
        if (!preview || preview.length < 2) return;
        ctx.strokeStyle = 'rgba(255, 255, 255, 0.12)';
        ctx.lineWidth = 1.5;
        ctx.setLineDash([3, 5]);
        ctx.beginPath();
        for (var i = 0; i < preview.length; i++) {
          var p = preview[i];
          var sp = worldToScreen(p.x, p.y, w, h, pxScale);
          if (i === 0) ctx.moveTo(sp.x, sp.y);
          else ctx.lineTo(sp.x, sp.y);
        }
        ctx.stroke();
        ctx.setLineDash([]);

        ctx.fillStyle = 'rgba(255, 255, 255, 0.08)';
        for (var j = 0; j < preview.length; j++) {
          var pj = preview[j];
          var spj = worldToScreen(pj.x, pj.y, w, h, pxScale);
          ctx.beginPath();
          ctx.arc(spj.x, spj.y, 2, 0, Math.PI * 2);
          ctx.fill();
        }
      }

      // Draw traffic lights
      function drawTrafficLights(lights, w, h, pxScale) {
        if (!lights) return;
        for (var i = 0; i < lights.length; i++) {
          var lt = lights[i];
          var sp = worldToScreen(lt.x, lt.y, w, h, pxScale);
          var radius = Math.max(4, Math.min(10, 10 - (lt.y / LOOKAHEAD) * 6));
          var r = Math.round(lt.r * 255);
          var g = Math.round(lt.g * 255);
          var bval = Math.round(lt.b * 255);

          // Glow
          var gradient = ctx.createRadialGradient(sp.x, sp.y, 0, sp.x, sp.y, radius * 3);
          gradient.addColorStop(0, 'rgba(' + r + ',' + g + ',' + bval + ', 0.3)');
          gradient.addColorStop(1, 'rgba(' + r + ',' + g + ',' + bval + ', 0)');
          ctx.fillStyle = gradient;
          ctx.fillRect(sp.x - radius * 3, sp.y - radius * 3, radius * 6, radius * 6);

          // Circle
          ctx.beginPath();
          ctx.arc(sp.x, sp.y, radius, 0, Math.PI * 2);
          ctx.fillStyle = 'rgba(' + r + ',' + g + ',' + bval + ', 0.9)';
          ctx.fill();
          ctx.strokeStyle = 'rgba(255, 255, 255, 0.3)';
          ctx.lineWidth = 1;
          ctx.stroke();

          // Pole hint
          ctx.strokeStyle = 'rgba(150, 150, 150, 0.3)';
          ctx.lineWidth = 1;
          ctx.beginPath();
          ctx.moveTo(sp.x, sp.y + radius);
          ctx.lineTo(sp.x, sp.y + radius + 15);
          ctx.stroke();
        }
      }

      // Draw a vehicle as car-shaped rectangle with direction
      function drawVehicleShape(centerX, centerY, heading, speed, w, h) {
        var size = Math.max(5, Math.min(16, 16 - (centerY / LOOKAHEAD) * 10));
        var len = size * 1.4;
        var wid = size * 0.7;

        var vehColor;
        if (heading > 0.7) {
          vehColor = COLOR_VEHICLE_SAME;
        } else if (heading < -0.7) {
          vehColor = COLOR_VEHICLE_ONCOMING;
        } else {
          vehColor = COLOR_VEHICLE_OTHER;
        }

        ctx.fillStyle = vehColor;
        ctx.fillRect(centerX - wid / 2, centerY - len / 2, wid, len);

        // Windshield highlight
        ctx.fillStyle = 'rgba(255, 255, 255, 0.15)';
        var wsY = heading > 0 ? centerY - len * 0.25 : centerY + len * 0.25;
        ctx.fillRect(centerX - wid * 0.35, wsY - len * 0.1, wid * 0.7, len * 0.2);

        // Speed label
        ctx.fillStyle = 'rgba(255, 255, 255, 0.6)';
        ctx.font = '8px Arial, sans-serif';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'bottom';
        ctx.fillText(Math.round(speed) + '', centerX, centerY - len / 2 - 2);
      }

      // Draw overtake path preview
      function drawOvertakePath(w, h, pxScale) {
        if (vm.overtake_state === 'idle' || !vm.overtake_state) return;
        var dir = vm.overtake_direction || 0;
        if (dir === 0) return;

        var pathColor = (vm.overtake_state === 'changing' || vm.overtake_state === 'signaling')
          ? COLOR_OVERTAKE_ACTIVE : COLOR_OVERTAKE_PATH;

        var currentOffset = vm.lane_offset || 0;
        var laneW = vm.lane_width || 3.75;
        var targetOffset = currentOffset + dir * laneW;

        ctx.strokeStyle = pathColor;
        ctx.lineWidth = 3;
        ctx.setLineDash([8, 6]);
        ctx.beginPath();
        for (var t = 0; t <= 1; t += 0.05) {
          var y = t * LOOKAHEAD * 0.6 + 3;
          var smoothT = t * t * (3 - 2 * t);
          var x = currentOffset + (targetOffset - currentOffset) * smoothT;
          var sp = worldToScreen(x, y, w, h, pxScale);
          if (t === 0) ctx.moveTo(sp.x, sp.y);
          else ctx.lineTo(sp.x, sp.y);
        }
        ctx.stroke();
        ctx.setLineDash([]);

        // Direction arrow
        var midT = 0.5;
        var midY = midT * LOOKAHEAD * 0.6 + 3;
        var midX = currentOffset + (targetOffset - currentOffset) * midT;
        var arrowPos = worldToScreen(midX, midY, w, h);
        ctx.fillStyle = pathColor;
        ctx.beginPath();
        var arrowSize = 8;
        ctx.moveTo(arrowPos.x + dir * arrowSize, arrowPos.y);
        ctx.lineTo(arrowPos.x, arrowPos.y - arrowSize * 0.6);
        ctx.lineTo(arrowPos.x, arrowPos.y + arrowSize * 0.6);
        ctx.closePath();
        ctx.fill();
      }

      // Main scene renderer — uses CSS pixel dimensions so that the DPR
      // transform (set by syncCanvasSize) maps them correctly to device pixels.
      function drawScene() {
        var w = _cssView.width;
        var h = _cssView.height;
        if (w < _minCanvasSize || h < _minCanvasSize) return;

        // Compute pixel scale so the road fills a consistent proportion of
        // the view regardless of panel size.  Based on REFERENCE_WIDTH.
        var pxScale = Math.max(0.75, Math.min(w / REFERENCE_WIDTH, 1.8));

        // Clear
        ctx.fillStyle = COLOR_BG;
        ctx.fillRect(0, 0, w, h);

        // Determine lane geometry
        var laneW = vm.lane_width || 3.75;
        var leftEdge = -(laneW / 2);
        var rightEdge = laneW / 2;
        var laneColor = (vm.lane_centering_active || vm.autopilot_active) ? COLOR_LANE_ACTIVE : COLOR_LANE_IDLE;

        // Road surface + terrain shoulders
        drawRoadSurface(leftEdge - 0.3, rightEdge + 0.3, w, h, pxScale);

        // Road edge curbs
        drawLaneLine(leftEdge - 0.3, 0, LOOKAHEAD, COLOR_CURB_LINE, 1.5, false, w, h, pxScale);
        drawLaneLine(rightEdge + 0.3, 0, LOOKAHEAD, COLOR_CURB_LINE, 1.5, false, w, h, pxScale);

        // Road preview waypoints (curvature)
        drawRoadPreview(vm.road_preview, w, h, pxScale);

        // Draw all lane lines from lane_offsets
        var drawnOffsets = {};
        if (vm.lane_offsets && vm.lane_offsets.length > 0) {
          for (var li = 0; li < vm.lane_offsets.length; li++) {
            var off = vm.lane_offsets[li];
            if (drawnOffsets[off]) continue;
            drawnOffsets[off] = true;

            var isPlayerLane = Math.abs(off) < 0.5;
            var isCenterLine = (li > 0 && li < vm.lane_offsets.length - 1);

            var col = isPlayerLane ? laneColor : (isCenterLine ? 'rgba(200, 200, 200, 0.25)' : 'rgba(150, 150, 150, 0.3)');
            var lw = isPlayerLane ? 2.5 : 2.0;
            var dashed = isCenterLine || (!isPlayerLane && li > 0);
            drawLaneLine(off, 0, LOOKAHEAD, col, lw, dashed, w, h, pxScale);
          }
        } else {
          // Fallback: basic two-lane rendering
          drawLaneLine(leftEdge, 0, LOOKAHEAD, laneColor, 2.5, false, w, h, pxScale);
          drawLaneLine(rightEdge, 0, LOOKAHEAD, laneColor, 2.5, false, w, h, pxScale);
          drawLaneLine(0, 5, LOOKAHEAD, 'rgba(200, 200, 200, 0.3)', 2.0, true, w, h, pxScale);
        }

        // Road edge boundaries
        if (vm.road_left_edge !== undefined && vm.road_right_edge !== undefined) {
          drawLaneLine(vm.road_left_edge, 0, LOOKAHEAD, 'rgba(255, 200, 100, 0.2)', 2, false, w, h, pxScale);
          drawLaneLine(vm.road_right_edge, 0, LOOKAHEAD, 'rgba(255, 200, 100, 0.2)', 2, false, w, h, pxScale);
        }

        // Overtake path preview
        drawOvertakePath(w, h, pxScale);

        // Traffic lights
        drawTrafficLights(vm.traffic_lights, w, h, pxScale);

        // Nearby vehicles
        if (vm.nearby_vehicles) {
          for (var vi = 0; vi < vm.nearby_vehicles.length; vi++) {
            var v = vm.nearby_vehicles[vi];
            if (v.y > -10 && v.y < LOOKAHEAD + 5 && Math.abs(v.x) < 25) {
              var vpos = worldToScreen(v.x, v.y, w, h, pxScale);
              var heading = v.heading !== undefined ? v.heading : 1;
              drawVehicleShape(vpos.x, vpos.y, heading, v.speed, w, h);
            }
          }
        }

        // Our car
        var carBottom = worldToScreen(0, -2, w, h, pxScale);
        var carLen = CAR_LENGTH * 0.3;
        var carWid = CAR_WIDTH * 5.5;
        ctx.fillStyle = COLOR_CAR;
        ctx.fillRect(w / 2 - carWid / 2, carBottom.y - carLen, carWid, carLen);

        if (vm.autopilot_active) {
          ctx.strokeStyle = 'rgba(60, 180, 255, 0.4)';
          ctx.lineWidth = 2;
          ctx.strokeRect(w / 2 - carWid / 2, carBottom.y - carLen, carWid, carLen);
        }

        // ACC set speed (top center)
        if (vm.acc_active && vm.acc_set_speed > 0) {
          ctx.fillStyle = COLOR_ACC_SET;
          ctx.font = 'bold 28px Arial, sans-serif';
          ctx.textAlign = 'center';
          ctx.textBaseline = 'top';
          ctx.fillText(Math.round(vm.acc_set_speed) + '', w / 2, 8);
        }

        // Speed limit sign
        if (vm.speed_limit) {
          var slPos = worldToScreen((vm.lane_width || 3.75) * 0.8, 5, w, h);
          ctx.beginPath();
          ctx.arc(slPos.x, slPos.y - 10, 20, 0, Math.PI * 2);
          ctx.strokeStyle = '#ff3333';
          ctx.lineWidth = 3;
          ctx.stroke();
          ctx.fillStyle = '#ffffff';
          ctx.font = 'bold 16px Arial, sans-serif';
          ctx.textAlign = 'center';
          ctx.textBaseline = 'middle';
          ctx.fillText(vm.speed_limit, slPos.x, slPos.y - 10);
        }

        // Overtake status indicator
        if (vm.overtake_state && vm.overtake_state !== 'idle') {
          var stateLabels = {
            signaling: 'LANE CHANGE',
            changing: 'CHANGING',
            overtaking: 'PASSING',
            returning: 'RETURNING',
            abort: 'ABORT'
          };
          var label = stateLabels[vm.overtake_state] || vm.overtake_state.toUpperCase();
          ctx.fillStyle = COLOR_OVERTAKE_ACTIVE;
          ctx.font = 'bold 11px Arial, sans-serif';
          ctx.textAlign = 'left';
          ctx.textBaseline = 'top';
          ctx.fillText('\u25C8 ' + label, 8, h - 18);
        }
      }

      // Receive data from extension
      function onData(data) {
        $scope.$evalAsync(function () {
          try {
            var status = typeof data === 'string' ? JSON.parse(data) : data;

            vm.speed = status.speed || 0;
            vm.speed_limit = status.speed_limit;
            vm.acc_active = status.acc_active || false;
            vm.acc_set_speed = status.acc_set_speed || 0;
            vm.lane_centering_active = status.lane_centering_active || false;
            vm.autopilot_active = status.autopilot_active || false;
            vm.driving_profile = status.driving_profile || 'comfort';
            vm.following_time = status.following_time || 1.0;
            vm.lane_offset = status.lane_offset;
            vm.on_road = status.on_road;
            vm.lane_width = status.lane_width || 3.75;

            vm.nearby_vehicles = status.nearby_vehicles || [];

            // Enhanced visualization data
            vm.lane_offsets = status.lane_offsets || null;
            vm.road_left_edge = status.road_left_edge;
            vm.road_right_edge = status.road_right_edge;
            vm.road_preview = status.road_preview || null;
            vm.traffic_lights = status.traffic_lights || null;

            // Overtake state
            vm.overtake_state = status.overtake_state || 'idle';
            vm.overtake_active = status.overtake_active || false;
            vm.overtake_direction = status.overtake_direction || 0;

            updateStatusText();
            drawScene();
          } catch (e) {
            // Ignore parse errors
          }
        });
      }

      // Listen for messages from the engine
      var unbind = $scope.$on('messageFromEngine', function (event, data) {
        if (data) {
          // Handle raw string from gui.sendSimpleMessage
          if (typeof data === 'string') {
            onData(data);
          }
          // Handle wrapped {source, data} from framework — unwrap inner data
          else if (data.data && (data.source === 'autopilot_vision' || data.source === 'adas_config')) {
            onData(data.data);
          }
          // Handle direct object (with or without source field)
          else if (typeof data === 'object') {
            onData(data);
          }
        }
      });

      // Poll for data — filter out error responses from Lua
      function safeOnData(result) {
        if (result && typeof result === 'string' && result.indexOf('error') >= 0) return;
        if (result) onData(result);
      }

      // Polling only starts once the extension actually exposes the getter:
      // calling a missing field from Lua spams FATAL errors several times
      // per second.
      var pollTimer = null;
      var probeTimer = setInterval(function () {
        bngApi.engineLua('(extensions.driver_assistance_angelo234 or {}).getADASStatus ~= nil', function (present) {
          if (present === true && !pollTimer) {
            clearInterval(probeTimer);
            probeTimer = null;
            pollTimer = setInterval(function () {
              bngApi.engineLua(
                'extensions.driver_assistance_angelo234.getADASStatus()',
                safeOnData
              );
            }, 100);
            // Initial load
            bngApi.engineLua(
              'extensions.driver_assistance_angelo234.getADASStatus()',
              safeOnData
            );
          }
        });
      }, 1000);

      // Background render loop — ensures canvas stays drawn even if data
      // flow is interrupted (e.g. extension still initialising).
      var _bgRenderInterval = setInterval(function () {
        if (_cssView.width > 0 && _cssView.height > 0) {
          drawScene();
        }
      }, 250);

      // --- Canvas resize (matches laneCenteringAssistApp reference pattern) ---
      // Uses canvas.clientWidth/clientHeight (CSS layout size) with
      // devicePixelRatio scaling so the pixel buffer matches the display
      // resolution.  This prevents "zoom out" effects on HiDPI screens.
      // All drawing functions receive CSS-pixel dimensions; the ctx transform
      // handles DPR scaling automatically.

      var _cssView = { width: 0, height: 0 };
      var _syncWidth = -1;
      var _syncHeight = -1;
      var _resizeTimer = null;
      var _minCanvasSize = 32;
      var _maxCanvasSize = 4096;

      function syncCanvasSize() {
        if (!canvas) return { width: 0, height: 0 };
        var cssW = canvas.clientWidth;
        var cssH = canvas.clientHeight;
        if (!cssW || !cssH || cssW < _minCanvasSize || cssH < _minCanvasSize) {
          ctx.setTransform(1, 0, 0, 1, 0, 0);
          _cssView.width = 0;
          _cssView.height = 0;
          return _cssView;
        }
        var dpr = (typeof window !== 'undefined' && window.devicePixelRatio) ? window.devicePixelRatio : 1;
        var pxW = Math.round(cssW * dpr);
        var pxH = Math.round(cssH * dpr);
        // Clamp to prevent insane sizes
        pxW = Math.min(pxW, _maxCanvasSize);
        pxH = Math.min(pxH, _maxCanvasSize);
        if (pxW !== _syncWidth || pxH !== _syncHeight) {
          _syncWidth = pxW;
          _syncHeight = pxH;
          canvas.width = pxW;
          canvas.height = pxH;
        }
        ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        _cssView.width = cssW;
        _cssView.height = cssH;
        return _cssView;
      }

      function resize() {
        var view = syncCanvasSize();
        if (view.width > 0 && view.height > 0) {
          drawScene();
        } else if (!_resizeTimer) {
          _resizeTimer = setTimeout(function () {
            _resizeTimer = null;
            resize();
          }, 300);
        }
      }

      // Use ResizeObserver on the canvas element (same as reference app)
      var _resizeDebounce = null;
      var resizeObserver = null;
      if (window.ResizeObserver) {
        resizeObserver = new ResizeObserver(function () {
          if (_resizeDebounce) clearTimeout(_resizeDebounce);
          _resizeDebounce = setTimeout(function () {
            _resizeDebounce = null;
            resize();
          }, 50);
        });
        resizeObserver.observe(canvas); // observe the canvas, not parent
      }
      window.addEventListener('resize', resize);

      // Initial sizing: try a few times until canvas has layout size
      var _initRetries = 0;
      function initResize() {
        var cssW = canvas.clientWidth;
        var cssH = canvas.clientHeight;
        if ((cssW < _minCanvasSize || cssH < _minCanvasSize) && _initRetries < 15) {
          _initRetries++;
          setTimeout(initResize, 200);
        } else {
          resize();
        }
      }
      setTimeout(initResize, 100);

      $scope.$on('$destroy', function () {
        if (probeTimer) clearInterval(probeTimer);
        if (pollTimer) clearInterval(pollTimer);
        clearInterval(_bgRenderInterval);
        if (typeof unbind === 'function') unbind();
        window.removeEventListener('resize', resize);
        if (_resizeDebounce) clearTimeout(_resizeDebounce);
        if (_resizeTimer) clearTimeout(_resizeTimer);
        if (resizeObserver && resizeObserver.disconnect) resizeObserver.disconnect();
      });
    }],
    controllerAs: 'vm'
  };
}]);