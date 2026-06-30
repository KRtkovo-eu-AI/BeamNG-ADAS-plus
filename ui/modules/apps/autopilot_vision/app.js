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
      var LANE_WIDTH = 3.75;    // meters
      var LOOKAHEAD = 50;       // meters
      var CAR_WIDTH = 1.8;      // meters
      var CAR_LENGTH = 4.5;     // meters

      // Colors (Tesla-inspired)
      var COLOR_BG = '#111';
      var COLOR_LANE_ACTIVE = 'rgba(60, 200, 80, 0.7)';   // green when active
      var COLOR_LANE_IDLE = 'rgba(100, 100, 100, 0.4)';    // grey when standby
      var COLOR_CAR = 'rgba(255, 255, 255, 0.15)';
      var COLOR_VEHICLE = 'rgba(200, 50, 50, 0.6)';
      var COLOR_SPEED_LIMIT = '#ffffff';
      var COLOR_ACC_SET = 'rgba(60, 180, 255, 0.9)';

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

      // Draw a lane marking segment
      function drawLaneSegment(x, yStart, yEnd, laneColor, dashed) {
        ctx.strokeStyle = laneColor;
        ctx.lineWidth = 2.5;

        if (dashed) {
          ctx.setLineDash([5, 8]);
        } else {
          ctx.setLineDash([]);
        }

        ctx.beginPath();
        ctx.moveTo(x, yStart);
        ctx.lineTo(x, yEnd);
        ctx.stroke();
        ctx.setLineDash([]);
      }

      // Draw the bird's-eye view
      function drawScene() {
        var w = canvas.width;
        var h = canvas.height;

        // Clear
        ctx.fillStyle = COLOR_BG;
        ctx.fillRect(0, 0, w, h);

        // Perspective scaling
        var vanishingY = h * 0.35;
        var bottomY = h * 0.95;
        var scaleBottom = 6.0;    // meters per 100px at bottom
        var scaleTop = 1.0;       // meters per 100px at top

        // Helper: map world coordinates to screen
        function worldToScreen(wx, wy) {
          // wy = distance ahead (positive = forward)
          // wx = lateral offset (positive = right)
          var t = wy / LOOKAHEAD;  // 0 at bottom, 1 at horizon
          t = Math.max(0, Math.min(1, t));
          var y = bottomY - (bottomY - vanishingY) * t;

          var scale = scaleBottom + (scaleTop - scaleBottom) * t;
          var x = w / 2 + wx * scale;

          return { x: x, y: y };
        }

        // Draw lane lines
        var laneColor = (vm.lane_centering_active || vm.autopilot_active) ? COLOR_LANE_ACTIVE : COLOR_LANE_IDLE;
        var centerX = 0;

        // Left lane line (solid)
        var leftEdge = -LANE_WIDTH / 2;
        var rightEdge = LANE_WIDTH / 2;

        // Draw road surface
        ctx.fillStyle = 'rgba(40, 40, 45, 0.6)';
        ctx.beginPath();
        var bl = worldToScreen(leftEdge - 0.5, 0);
        var br = worldToScreen(rightEdge + 0.5, 0);
        var tl = worldToScreen(leftEdge - 0.5, LOOKAHEAD);
        var tr = worldToScreen(rightEdge + 0.5, LOOKAHEAD);
        ctx.moveTo(bl.x, bl.y);
        ctx.lineTo(br.x, br.y);
        ctx.lineTo(tr.x, tr.y);
        ctx.lineTo(tl.x, tl.y);
        ctx.closePath();
        ctx.fill();

        // Left lane line
        var p1 = worldToScreen(leftEdge, 0);
        var p2 = worldToScreen(leftEdge, LOOKAHEAD);
        drawLaneSegment(
          (p1.x + p2.x) / 2,
          Math.min(p1.y, p2.y),
          Math.max(p1.y, p2.y),
          laneColor, false
        );

        // Right lane line
        var p3 = worldToScreen(rightEdge, 0);
        var p4 = worldToScreen(rightEdge, LOOKAHEAD);
        drawLaneSegment(
          (p3.x + p4.x) / 2,
          Math.min(p3.y, p4.y),
          Math.max(p3.y, p4.y),
          laneColor, false
        );

        // Center dashed line
        var pc1 = worldToScreen(0, 5);
        var pc2 = worldToScreen(0, LOOKAHEAD);
        drawLaneSegment(
          (pc1.x + pc2.x) / 2,
          Math.min(pc1.y, pc2.y),
          Math.max(pc1.y, pc2.y),
          'rgba(200, 200, 200, 0.3)', true
        );

        // Draw our car
        var carBottom = worldToScreen(0, -2);
        var carTop = worldToScreen(0, CAR_LENGTH);
        ctx.fillStyle = COLOR_CAR;
        var cw = CAR_WIDTH * scaleBottom;
        var ch = (carBottom.y - carTop.y) * 0.3;
        ctx.fillRect(w / 2 - cw / 2, carBottom.y - ch, cw, ch);

        // Draw ACC set speed arc (top center)
        if (vm.acc_active && vm.acc_set_speed > 0) {
          ctx.fillStyle = COLOR_ACC_SET;
          ctx.font = 'bold 28px Arial, sans-serif';
          ctx.textAlign = 'center';
          ctx.textBaseline = 'top';
          ctx.fillText(Math.round(vm.acc_set_speed) + '', w / 2, 8);
        }

        // Draw speed limit sign (bottom right of visual field)
        if (vm.speed_limit) {
          var slScreen = worldToScreen(LANE_WIDTH * 0.7, 5);
          // Speed limit circle
          ctx.beginPath();
          ctx.arc(slScreen.x, slScreen.y - 10, 22, 0, Math.PI * 2);
          ctx.strokeStyle = '#fff';
          ctx.lineWidth = 3;
          ctx.stroke();
          ctx.fillStyle = COLOR_SPEED_LIMIT;
          ctx.font = 'bold 18px Arial, sans-serif';
          ctx.textAlign = 'center';
          ctx.textBaseline = 'middle';
          ctx.fillText(vm.speed_limit, slScreen.x, slScreen.y - 10);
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
            vm.lane_width = status.lane_width;

            updateStatusText();
            drawScene();
          } catch (e) {
            // Ignore
          }
        });
      }

      // Listen for messages from the extension
      var unbind = $scope.$on('messageFromEngine', function (event, data) {
        if (data && (data.source === 'autopilot_vision' || data.source === 'adas_config')) {
          onData(data);
        }
      });

      // Poll for data
      var pollTimer = setInterval(function () {
        bngApi.engineLua(
          'extensions.driver_assistance_angelo234.getADASStatus()',
          function (result) {
            if (result) onData(result);
          }
        );
      }, 100);

      // Initial load
      bngApi.engineLua(
        'extensions.driver_assistance_angelo234.getADASStatus()',
        function (result) {
          if (result) onData(result);
        }
      );

      // Handle resize
      function resize() {
        var rect = canvas.parentElement.getBoundingClientRect();
        canvas.width = rect.width;
        canvas.height = rect.height;
        drawScene();
      }

      window.addEventListener('resize', resize);
      setTimeout(resize, 100);

      $scope.$on('$destroy', function () {
        clearInterval(pollTimer);
        if (typeof unbind === 'function') unbind();
        window.removeEventListener('resize', resize);
      });
    }],
    controllerAs: 'vm'
  };
}]);
