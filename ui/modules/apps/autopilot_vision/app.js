angular.module('beamng.apps').directive('autopilotVisionApp', [function () {
  return {
    templateUrl: '/ui/modules/apps/autopilot_vision/app.html',
    replace: true,
    restrict: 'EA',
    scope: true,
    controller: ['$scope', '$element', function ($scope, $element) {
      var canvas = $element.find('canvas')[0];
      var ctx = canvas.getContext('2d');
      var W = 800, H = 450;
      // One pinhole camera for the asphalt, markings, cars and pedestrians.
      // Tuned to the reference's low horizon, large near-car roadway and
      // rear-above view (ego rear edge reaches the bottom of a 16:9 canvas).
      var BACK = 34, FOCAL = 1150, CAMERA_HEIGHT = 11.4, HORIZON = 38;
      var state = {};
      var roadData = {roads: [], count: 0, total: 0, error: null};
      var oldPose = null, newPose = null, poseReceivedAt = 0, poseInterval = 110;
      var oldCars = {}, newCars = {};
      var view = { width: 0, height: 0, dpr: 1 };
      var raf = null, lastDraw = 0, disposed = false;
      var roadTimer = null, probeTimer = null, statusTimer = null, resizeObserver = null;
      var vehicleRectTimer = null, lastVehicleRect = '', lastVehicleRectSentAt = 0;
      var statusPollInFlight = false, statusPollSeq = 0, statusPollTimeout = null;
      var lastMessageAt = 0;

      function valid(n) { return typeof n === 'number' && isFinite(n); }
      function clamp(n, lo, hi) { return Math.max(lo, Math.min(hi, n)); }
      function point(x, y, z) {
        var depth = BACK + y;
        if (depth < 1) return null;
        var scale = FOCAL / depth;
        return { x: W * 0.5 + x * scale, y: HORIZON + (CAMERA_HEIGHT - (z || 0)) * scale, s: scale };
      }
      function local(world, pose) {
        var dx = world.x - pose.x, dy = world.y - pose.y;
        return { x: dx * pose.rx + dy * pose.ry, y: dx * pose.fx + dy * pose.fy };
      }
      function world(rel, pose) {
        return { x: pose.x + pose.rx * rel.x + pose.fx * rel.y,
          y: pose.y + pose.ry * rel.x + pose.fy * rel.y };
      }
      function normalizedPose(p) {
        if (!p || !valid(p.x) || !valid(p.y) || !valid(p.fx) || !valid(p.fy)) return null;
        var len = Math.sqrt(p.fx * p.fx + p.fy * p.fy) || 1;
        return { x: p.x, y: p.y, fx: p.fx / len, fy: p.fy / len,
          z: valid(p.z) ? p.z : 0, gz: valid(p.gz) ? p.gz : 0,
          rx: p.fy / len, ry: -p.fx / len };
      }
      function displayPose(now) {
        if (!newPose) return { x: 0, y: 0, z: 0, gz: 0, fx: 0, fy: 1, rx: 1, ry: 0, alpha: 1 };
        if (!oldPose) {
          return { x: newPose.x, y: newPose.y, z: newPose.z, gz: newPose.gz,
            fx: newPose.fx, fy: newPose.fy,
            rx: newPose.rx, ry: newPose.ry, alpha: 1 };
        }
        // One-sample interpolation delay removes 10 Hz jumps without ever
        // caching map links in a stale ego-relative coordinate frame.
        var t = clamp((now - poseReceivedAt) / poseInterval, 0, 1);
        var fx = oldPose.fx + (newPose.fx - oldPose.fx) * t;
        var fy = oldPose.fy + (newPose.fy - oldPose.fy) * t;
        var norm = Math.sqrt(fx * fx + fy * fy) || 1;
        fx /= norm; fy /= norm;
        return { x: oldPose.x + (newPose.x - oldPose.x) * t,
          y: oldPose.y + (newPose.y - oldPose.y) * t,
          z: oldPose.z + (newPose.z - oldPose.z) * t,
          gz: oldPose.gz + (newPose.gz - oldPose.gz) * t,
          fx: fx, fy: fy, rx: fy, ry: -fx, alpha: t };
      }
      function polygon(pts, fill) {
        if (!pts || pts.length < 3) return;
        ctx.fillStyle = fill;
        ctx.beginPath();
        ctx.moveTo(pts[0].x, pts[0].y);
        for (var i = 1; i < pts.length; i++) ctx.lineTo(pts[i].x, pts[i].y);
        ctx.closePath(); ctx.fill();
      }
      function rounded(pts, fill) {
        ctx.fillStyle = fill;
        ctx.beginPath();
        var n = pts.length;
        var last = pts[n - 1], first = pts[0];
        ctx.moveTo((last.x + first.x) * 0.5, (last.y + first.y) * 0.5);
        for (var i = 0; i < n; i++) {
          var p = pts[i], q = pts[(i + 1) % n];
          ctx.quadraticCurveTo(p.x, p.y, (p.x + q.x) * 0.5, (p.y + q.y) * 0.5);
        }
        ctx.closePath(); ctx.fill();
      }
      function gradient(stops) {
        var g = ctx.createLinearGradient(0, 0, 0, H);
        for (var i = 0; i < stops.length; i++) g.addColorStop(stops[i][0], stops[i][1]);
        return g;
      }

      function clipRoad(a, b) {
        // Clip the centreline before projection, so a link behind the camera
        // cannot turn into an enormous quad spanning the entire screen.
        var near = -9, far = 170;
        var dy = b.y - a.y;
        if (Math.abs(dy) < 1e-6) return (a.y < near || a.y > far) ? null : [a, b];
        if (Math.max(a.y, b.y) < near || Math.min(a.y, b.y) > far) return null;
        var first = dy > 0 ? Math.max(0, (near - a.y) / dy)
          : Math.max(0, (far - a.y) / dy);
        var last = dy > 0 ? Math.min(1, (far - a.y) / dy)
          : Math.min(1, (near - a.y) / dy);
        if (first > last) return null;
        function at(t) { return { x: a.x + (b.x - a.x) * t,
          y: a.y + dy * t, z: (a.z || 0) + ((b.z || 0) - (a.z || 0)) * t,
          r: a.r + (b.r - a.r) * t }; }
        return [at(first), at(last)];
      }
      function samplePath(path, x, y) {
        if (!path || path.length === 0) return null;
        var best = null;
        for (var i = 1; i < path.length; i++) {
          var a = path[i - 1], b = path[i];
          var dx = b.x - a.x, dy = b.y - a.y;
          var lenSq = dx * dx + dy * dy;
          var t = lenSq > 1e-8 ? clamp(((x - a.x) * dx + (y - a.y) * dy) / lenSq, 0, 1) : 0;
          var px = a.x + dx * t, py = a.y + dy * t;
          var ox = x - px, oy = y - py, distanceSq = ox * ox + oy * oy;
          if (!best || distanceSq < best.distanceSq) {
            var len = Math.sqrt(lenSq);
            best = {x: px, y: py,
              z: (a.z || 0) + ((b.z || 0) - (a.z || 0)) * t,
              distance: Math.sqrt(distanceSq), distanceSq: distanceSq,
              dx: len > 1e-6 ? dx / len : 0, dy: len > 1e-6 ? dy / len : 0};
          }
        }
        if (best) return best;
        var p = path[0], px0 = x - p.x, py0 = y - p.y;
        return {x: p.x, y: p.y, z: p.z || 0,
          distance: Math.sqrt(px0 * px0 + py0 * py0), dx: 0, dy: 0};
      }
      function roadLevelMatches(z, x, y, reference) {
        var sample = samplePath(reference, x, y);
        if (sample && sample.distance <= 35) {
          return Math.abs(z - sample.z) <= 3 + Math.min(1.5, sample.distance * 0.05);
        }
        var distance = Math.sqrt(x * x + y * y);
        var tolerance = 3.5 + Math.min(4.5, distance * 0.025);
        return Math.abs(z) <= tolerance;
      }
      function fixtureDirectionMatches(dirx, diry, x, y, pose, reference) {
        if (!valid(dirx) || !valid(diry)) return true;
        var sample = samplePath(reference, x, y);
        var hx = sample && sample.distance <= 35 ? sample.dx : pose.fx;
        var hy = sample && sample.distance <= 35 ? sample.dy : pose.fy;
        var hl = Math.sqrt(hx * hx + hy * hy), dl = Math.sqrt(dirx * dirx + diry * diry);
        return hl < 1e-6 || dl < 1e-6 || (hx * dirx + hy * diry) / (hl * dl) >= 0.3;
      }
      function prepareRoads(roads, pose, reference) {
        var visible = [];
        if (!roads) return visible;
        for (var i = 0; i < roads.length; i++) {
          var link = roads[i];
          if (!valid(link.x1) || !valid(link.y1) || !valid(link.x2) || !valid(link.y2)) continue;
          var a = local({x: link.x1, y: link.y1}, pose);
          var b = local({x: link.x2, y: link.y2}, pose);
          a.r = clamp(link.r1 || 3.5, 1.5, 18);
          b.r = clamp(link.r2 || 3.5, 1.5, 18);
          a.z = valid(link.z1) && valid(pose.gz) ? link.z1 - pose.gz : 0;
          b.z = valid(link.z2) && valid(pose.gz) ? link.z2 - pose.gz : 0;
          var midX = (a.x + b.x) * 0.5, midY = (a.y + b.y) * 0.5;
          var midZ = (a.z + b.z) * 0.5;
          if (!roadLevelMatches(midZ, midX, midY, reference)) continue;
          var clip = clipRoad(a, b);
          if (!clip) continue;
          a = clip[0]; b = clip[1];
          var pa = point(a.x, a.y, a.z), pb = point(b.x, b.y, b.z);
          if (!pa || !pb) continue;
          var maxR = Math.max(a.r * pa.s, b.r * pb.s);
          if (Math.max(pa.x, pb.x) + maxR < -35 || Math.min(pa.x, pb.x) - maxR > W + 35) continue;
          if (Math.min(pa.y, pb.y) - maxR > H + 30 || Math.max(pa.y, pb.y) + maxR < -35) continue;
          var dx = b.x - a.x, dy = b.y - a.y;
          var length = Math.sqrt(dx * dx + dy * dy);
          if (length < 0.001) continue;
          visible.push({a: a, b: b, nx: dy / length, ny: -dx / length,
            depth: (a.y + b.y) * 0.5, id: link.id,
            d1: link.d1 || 0, d2: link.d2 || 0, drive: link.drivability});
        }
        // Draw the map far-to-near. The spatial index deliberately returns a
        // stable graph order, not a visibility order; without this, a side
        // street could paint over the near edge of the road in front of it.
        visible.sort(function(a, b) {
          return b.depth - a.depth || (String(a.id) < String(b.id) ? -1 : 1);
        });
        return visible;
      }
      function roadShape(s, extra, fill) {
        var ra = s.a.r + extra, rb = s.b.r + extra;
        var p1 = point(s.a.x - s.nx * ra, s.a.y - s.ny * ra, s.a.z);
        var p2 = point(s.a.x + s.nx * ra, s.a.y + s.ny * ra, s.a.z);
        var p3 = point(s.b.x + s.nx * rb, s.b.y + s.ny * rb, s.b.z);
        var p4 = point(s.b.x - s.nx * rb, s.b.y - s.ny * rb, s.b.z);
        if (!p1 || !p2 || !p3 || !p4) return;
        polygon([p1, p2, p3, p4], fill);
        // Ground-plane circles connect links at a junction. Draw the border
        // pass for EVERY road first, then the asphalt pass for EVERY road:
        // internal borders disappear instead of forming a white graph grid.
        var ends = [s.a, s.b];
        for (var i = 0; i < 2; i++) {
          var c = ends[i], pc = point(c.x, c.y, c.z);
          var forward = point(c.x, c.y + Math.min(c.r + extra, 6), c.z);
          if (!pc || !forward) continue;
          var ry = Math.abs(pc.y - forward.y);
          if (ry < 0.3) continue;
          ctx.beginPath();
          ctx.ellipse(pc.x, pc.y, pc.s * (c.r + extra), ry, 0, 0, Math.PI * 2);
          ctx.fill();
        }
      }
      function drawNetwork(prepared) {
        var sidewalk = gradient([[0, '#191a1b'], [0.55, '#242527'], [1, '#303234']]);
        var curb = gradient([[0, '#1d1e20'], [0.55, '#303235'], [1, '#3c3e41']]);
        var asphalt = gradient([[0, '#151617'], [0.55, '#1e2022'], [1, '#282a2d']]);
        for (var pass = 0; pass < 3; pass++) {
          var extra = pass === 0 ? 1.9 : (pass === 1 ? 0.38 : 0);
          var fill = pass === 0 ? sidewalk : (pass === 1 ? curb : asphalt);
          for (var i = 0; i < prepared.length; i++) {
            ctx.globalAlpha = prepared[i].drive != null && prepared[i].drive < 0.25 ? 0.68 : 1;
            roadShape(prepared[i], extra, fill);
          }
        }
        ctx.globalAlpha = 1;
      }
      function pathLocal(worldPoints, pose) {
        var out = [];
        if (!worldPoints) return out;
        for (var i = 0; i < worldPoints.length; i++) {
          var p = worldPoints[i];
          if (p && valid(p.x) && valid(p.y)) {
            var q = local(p, pose);
            q.z = valid(p.z) ? p.z - (valid(pose.gz) ? pose.gz : 0) : 0;
            out.push(q);
          }
        }
        return out;
      }
      function nearestRoadPath(roads) {
        var best = null, bestScore = Infinity;
        for (var i = 0; i < roads.length; i++) {
          var a = roads[i].a, b = roads[i].b;
          var dx = b.x - a.x, dy = b.y - a.y;
          var l2 = dx * dx + dy * dy;
          if (l2 < 4) continue;
          var t = clamp((-a.x * dx - a.y * dy) / l2, 0, 1);
          var cx = a.x + dx * t, cy = a.y + dy * t;
          var heading = Math.abs(dy) / Math.sqrt(l2);
          var score = cx * cx + cy * cy + (1 - heading) * 80;
          if (score < bestScore && cy > -12 && cy < 20) {
            best = { a: a, b: b }; bestScore = score;
          }
        }
        if (!best) return [];
        var a = best.a, b = best.b;
        if (a.y > b.y) { var tmp = a; a = b; b = tmp; }
        var dirx = b.x - a.x, diry = b.y - a.y;
        var len = Math.sqrt(dirx * dirx + diry * diry) || 1;
        dirx /= len; diry /= len;
        return [{x: a.x - dirx * 15, y: a.y - diry * 15, z: a.z || 0},
          {x: b.x + dirx * 100, y: b.y + diry * 100, z: b.z || 0}];
      }
      function offsetPoint(path, i, dist) {
        var prev = path[Math.max(0, i - 1)], next = path[Math.min(path.length - 1, i + 1)];
        var dx = next.x - prev.x, dy = next.y - prev.y;
        var len = Math.sqrt(dx * dx + dy * dy) || 1;
        return {x: path[i].x + dy / len * dist,
          y: path[i].y - dx / len * dist, z: path[i].z || 0};
      }
      function routeBand(path, width) {
        if (!path || path.length < 2) return;
        var left = [], right = [], half = clamp(width * 0.26, 0.75, 1.05);
        var first = null;
        for (var i = 0; i < path.length; i++) {
          var p = path[i];
          if (p.y < 2.1 || p.y > 120) continue;
          var a = offsetPoint(path, i, -half), b = offsetPoint(path, i, half);
          var pa = point(a.x, a.y, a.z + 0.02), pb = point(b.x, b.y, b.z + 0.02);
          if (pa && pb) { left.push(pa); right.push(pb); if (!first) first = p; }
        }
        if (left.length < 2) return;
        var fill = gradient([[0, 'rgba(17,60,139,0.18)'],
          [0.52, 'rgba(15,76,165,0.55)'], [1, 'rgba(21,92,197,0.84)']]);
        polygon(left.concat(right.reverse()), fill);

        // Chevron paint is confined to the first ~25 m, as in the mockup.
        var walked = 0, nextMark = 4, startIndex = 0;
        for (var si = 0; si < path.length; si++) {
          if (path[si].y >= 2.1) { startIndex = si; break; }
        }
        ctx.lineJoin = 'round';
        for (var j = startIndex + 1; j < path.length && nextMark < 27; j++) {
          var p0 = path[j - 1], p1 = path[j];
          var vx = p1.x - p0.x, vy = p1.y - p0.y;
          var length = Math.sqrt(vx * vx + vy * vy);
          if (length < 0.01) continue;
          while (walked + length >= nextMark && nextMark < 27) {
            var t = (nextMark - walked) / length;
            var x = p0.x + vx * t, y = p0.y + vy * t;
            if (y > 3 && y < 30) {
              var fx = vx / length, fy = vy / length, rx = fy, ry = -fx;
              var z = (p0.z || 0) + ((p1.z || 0) - (p0.z || 0)) * t;
              var tip = point(x + fx * 0.42, y + fy * 0.42, z + 0.04);
              var l = point(x - fx * 0.28 - rx * half * 0.76,
                y - fy * 0.28 - ry * half * 0.76, z + 0.04);
              var r = point(x - fx * 0.28 + rx * half * 0.76,
                y - fy * 0.28 + ry * half * 0.76, z + 0.04);
              if (tip && l && r) {
                ctx.strokeStyle = 'rgba(40,135,253,0.86)';
                ctx.lineWidth = clamp(tip.s * 0.14, 2, 7);
                ctx.beginPath(); ctx.moveTo(l.x, l.y);
                ctx.lineTo(tip.x, tip.y); ctx.lineTo(r.x, r.y); ctx.stroke();
              }
            }
            nextMark += 2.8;
          }
          walked += length;
        }
        ctx.lineJoin = 'miter';
      }
      function intersectionZones(prepared, lane) {
        var zones = [], seen = {};
        for (var i = 0; i < prepared.length; i++) {
          var s = prepared[i];
          var ends = [[s.a, s.d1], [s.b, s.d2]];
          for (var j = 0; j < 2; j++) {
            var p = ends[j][0];
            if (ends[j][1] < 3 || p.y < 4 || p.y > 100) continue;
            var key = Math.round(p.x / 2) + ':' + Math.round(p.y / 2);
            if (seen[key]) continue;
            seen[key] = true;
            // Only interrupt markings where this node lies on OUR lane.
            var near = false;
            for (var k = 1; k < lane.length; k++) {
              var a = lane[k - 1], b = lane[k], dx = b.x - a.x, dy = b.y - a.y;
              var l2 = dx * dx + dy * dy;
              var t = l2 > 0 ? clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / l2, 0, 1) : 0;
              var off = Math.sqrt(Math.pow(p.x - a.x - t * dx, 2) + Math.pow(p.y - a.y - t * dy, 2));
              if (off < Math.min(p.r + 2, 11)) { near = true; break; }
            }
            if (near) zones.push({y: p.y, r: clamp(p.r * 0.9, 3, 9)});
          }
        }
        return zones;
      }
      function insideJunction(y, zones) {
        for (var i = 0; i < zones.length; i++) {
          if (Math.abs(zones[i].y - y) < zones[i].r) return true;
        }
        return false;
      }
      function stripe(path, offset, color, widthM, dashed, zones) {
        if (!path || path.length < 2) return;
        ctx.lineCap = 'round';
        var travelled = 0;
        for (var i = 1; i < path.length; i++) {
          var a = offsetPoint(path, i - 1, offset), b = offsetPoint(path, i, offset);
          var dx = b.x - a.x, dy = b.y - a.y;
          var len = Math.sqrt(dx * dx + dy * dy);
          if (len < 0.05) continue;
          var step = dashed ? 0.7 : 2.0;
          for (var d = 0; d < len; d += step) {
            var t = d / len, t2 = Math.min(1, (d + step) / len);
            var midY = a.y + dy * (t + t2) * 0.5;
            if (midY < -8 || midY > 125 || insideJunction(midY, zones)) continue;
            var cycle = (travelled + d) % 6.8;
            if (dashed && cycle > 3.3) continue;
            var z1 = (a.z || 0) + ((b.z || 0) - (a.z || 0)) * t;
            var z2 = (a.z || 0) + ((b.z || 0) - (a.z || 0)) * t2;
            var p1 = point(a.x + dx * t, a.y + dy * t, z1 + 0.035);
            var p2 = point(a.x + dx * t2, a.y + dy * t2, z2 + 0.035);
            if (!p1 || !p2) continue;
            ctx.lineWidth = clamp((p1.s + p2.s) * 0.5 * widthM, 0.6, 4.8);
            ctx.strokeStyle = color;
            ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke();
          }
          travelled += len;
        }
        ctx.lineCap = 'butt';
      }
      function drawLaneGuides(path, zones) {
        // This path is the actual Lane Centering world path, already offset
        // to the selected lane. Do not combine it with route-centred lane
        // offsets/road edges: they may be in another coordinate frame.
        // The map provides lane geometry, not paint color or dash patterns,
        // so render subdued model guides and never invent yellow/white paint.
        if (!path || path.length < 2 || !Array.isArray(state.vision_lane_world)
          || state.vision_lane_world.length < 2) return;
        var width = Number(state.lane_width);
        if (!valid(width) || width < 2.4 || width > 5.5) return;
        var guide = 'rgba(114,160,205,0.38)';
        stripe(path, -width * 0.5, guide, 0.045, false, zones);
        stripe(path, width * 0.5, guide, 0.045, false, zones);
      }

      function rgbaColor(color, factor) {
        var base = color || {r: 161, g: 165, b: 171};
        var r = valid(base.r) ? base.r : 160;
        var g = valid(base.g) ? base.g : 160;
        var b = valid(base.b) ? base.b : 160;
        if (Math.max(r, g, b) <= 1) { r *= 255; g *= 255; b *= 255; }
        return 'rgb(' + Math.round(clamp(r * factor + 4, 0, 255)) + ',' +
          Math.round(clamp(g * factor + 4, 0, 255)) + ',' +
          Math.round(clamp(b * factor + 4, 0, 255)) + ')';
      }
      function blend(a, b, t) {
        return {x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t};
      }
      function convexHull(points) {
        var sorted = points.filter(function (p) {
          return p && valid(p.x) && valid(p.y);
        }).map(function (p) { return {x: p.x, y: p.y}; });
        sorted.sort(function (a, b) { return a.x === b.x ? a.y - b.y : a.x - b.x; });
        if (sorted.length < 3) return sorted;
        function cross(o, a, b) {
          return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
        }
        var lower = [], upper = [];
        for (var i = 0; i < sorted.length; i++) {
          while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], sorted[i]) <= 0) {
            lower.pop();
          }
          lower.push(sorted[i]);
        }
        for (var j = sorted.length - 1; j >= 0; j--) {
          while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], sorted[j]) <= 0) {
            upper.pop();
          }
          upper.push(sorted[j]);
        }
        lower.pop(); upper.pop();
        return lower.concat(upper);
      }
      function punchVehicleCutout(points, scale) {
        var hull = convexHull(points);
        if (hull.length < 3) return false;
        var center = {x: 0, y: 0};
        for (var i = 0; i < hull.length; i++) {
          center.x += hull[i].x; center.y += hull[i].y;
        }
        center.x /= hull.length; center.y /= hull.length;
        var margin = clamp(scale * 0.035, 1.2, 3.4);
        for (var j = 0; j < hull.length; j++) {
          var dx = hull[j].x - center.x, dy = hull[j].y - center.y;
          var length = Math.sqrt(dx * dx + dy * dy) || 1;
          hull[j].x += dx / length * margin;
          hull[j].y += dy / length * margin;
        }
        ctx.save();
        ctx.globalCompositeOperation = 'destination-out';
        ctx.fillStyle = 'rgba(0,0,0,1)';
        ctx.beginPath();
        for (var k = 0; k < hull.length; k++) {
          if (k === 0) ctx.moveTo(hull[k].x, hull[k].y);
          else ctx.lineTo(hull[k].x, hull[k].y);
        }
        ctx.closePath(); ctx.fill();
        ctx.lineJoin = 'round'; ctx.lineWidth = margin * 2;
        ctx.strokeStyle = 'rgba(0,0,0,1)'; ctx.stroke();
        ctx.restore();
        return true;
      }
      function drawVehicle(x, y, ang, length, width, height, paint, lights, highlight, groundZ, showBothEnds) {
        var L = clamp(Number(length) || 4.5, 2.3, 12);
        var B = clamp(Number(width) || 1.9, 1.1, 3.2);
        var Z = clamp(Number(height) || 1.55, 1.15, 3.2);
        var fy = Math.cos(ang), fx = Math.sin(ang), rx = Math.cos(ang), ry = -Math.sin(ang);
        groundZ = valid(groundZ) ? groundZ : 0;
        function p(f, r, z) {
          return point(x + f * fx + r * rx, y + f * fy + r * ry, groundZ + (z || 0));
        }
        var c = point(x, y, groundZ);
        if (!c || c.x < -120 || c.x > W + 120 || c.y < -100 || c.y > H + 130) return;

        var half = B * 0.5, bodyH = Math.min(0.78, Z * 0.54);
        var rear = -L * 0.5, front = L * 0.5;
        // A tapered 10-point footprint, not a box: round hood, shoulders,
        // rear quarter and bumper follow a compact production-car silhouette.
        var shape = [
          [front * 0.96, 0], [front * 0.78, half * 0.66], [front * 0.46, half],
          [rear * 0.48, half], [rear * 0.88, half * 0.70], [rear, 0],
          [rear * 0.88, -half * 0.70], [rear * 0.48, -half],
          [front * 0.46, -half], [front * 0.78, -half * 0.66]
        ];
        var ground = [], body = [];
        for (var si = 0; si < shape.length; si++) {
          ground.push(p(shape[si][0], shape[si][1], 0.06));
          body.push(p(shape[si][0], shape[si][1], bodyH));
        }
        if (!ground[0] || !ground[5] || !body[0] || !body[5]) return;

        if (state.vision_vehicle_layer_active === true) {
          var maskCabRear = -L * 0.29, maskCabFront = L * 0.22;
          var maskRoofRear = -L * 0.19, maskRoofFront = L * 0.13;
          var maskRoofH = Math.min(Z * 0.94, bodyH + 0.92);
          var maskCabHalf = B * 0.405, maskRoofHalf = B * 0.34;
          var maskPoints = ground.concat(body);
          maskPoints.push(
            p(maskCabFront, -maskCabHalf, bodyH), p(maskCabFront, maskCabHalf, bodyH),
            p(maskCabRear, -maskCabHalf, bodyH), p(maskCabRear, maskCabHalf, bodyH),
            p(maskRoofFront, -maskRoofHalf, maskRoofH), p(maskRoofFront, maskRoofHalf, maskRoofH),
            p(maskRoofRear, -maskRoofHalf, maskRoofH), p(maskRoofRear, maskRoofHalf, maskRoofH)
          );
          for (var axleMask = -1; axleMask <= 1; axleMask += 2) {
            for (var sideMask = -1; sideMask <= 1; sideMask += 2) {
              maskPoints.push(p(axleMask * L * 0.30, sideMask * (half + 0.08), 0.28));
            }
          }
          if (punchVehicleCutout(maskPoints, c.s) && highlight) {
            ctx.strokeStyle = 'rgba(75,143,228,0.48)'; ctx.lineWidth = 1.1;
            ctx.beginPath();
            for (var maskOutline = 0; maskOutline < ground.length; maskOutline++) {
              if (maskOutline === 0) ctx.moveTo(ground[maskOutline].x, ground[maskOutline].y);
              else ctx.lineTo(ground[maskOutline].x, ground[maskOutline].y);
            }
            ctx.closePath(); ctx.stroke();
          }
          return;
        }

        var shadow = [p(front * 0.84, -half - 0.15, 0), p(front * 0.84, half + 0.15, 0),
          p(rear * 0.84, half + 0.15, 0), p(rear * 0.84, -half - 0.15, 0)];
        polygon(shadow, 'rgba(0,0,0,0.48)');
        // Keep the tire footprint subtle and yaw-aware. Large screen-aligned
        // ellipses made the near (usually rear) wheels stick out like blobs
        // when the perspective compressed the car into a small HUD sprite.
        var sideView = Math.abs(Math.sin(ang));
        ctx.fillStyle = 'rgba(10,12,14,0.86)';
        for (var axle = -1; axle <= 1; axle += 2) {
          for (var side = -1; side <= 1; side += 2) {
            var wheel = p(axle * L * 0.30, side * (half + 0.025), 0.24);
            if (!wheel) continue;
            ctx.beginPath();
            ctx.ellipse(wheel.x, wheel.y,
              Math.max(0.7, wheel.s * (0.055 + sideView * 0.09)),
              Math.max(1, wheel.s * 0.17), 0, 0, Math.PI * 2);
            ctx.fill();
          }
        }

        // Body sidewalls, then the rounded beltline skin.
        var sideL = [ground[7], ground[8], ground[9], ground[0], body[0], body[9], body[8], body[7]];
        var sideR = [ground[1], ground[2], ground[3], ground[4], body[4], body[3], body[2], body[1]];
        polygon(sideL, rgbaColor(paint, 0.62));
        polygon(sideR, rgbaColor(paint, 0.72));
        var bodyGrad = ctx.createLinearGradient(0, body[0].y, 0, ground[5].y);
        bodyGrad.addColorStop(0, rgbaColor(paint, 0.98));
        bodyGrad.addColorStop(1, rgbaColor(paint, 0.73));
        rounded(body, bodyGrad);

        var cabRear = -L * 0.29, cabFront = L * 0.22;
        var roofRear = -L * 0.19, roofFront = L * 0.13;
        var roofH = Math.min(Z * 0.94, bodyH + 0.92);
        var cbL = B * 0.405, rtL = B * 0.34;
        var cbFL = p(cabFront, -cbL, bodyH), cbFR = p(cabFront, cbL, bodyH);
        var cbRL = p(cabRear, -cbL, bodyH), cbRR = p(cabRear, cbL, bodyH);
        var rtFL = p(roofFront, -rtL, roofH), rtFR = p(roofFront, rtL, roofH);
        var rtRL = p(roofRear, -rtL, roofH), rtRR = p(roofRear, rtL, roofH);
        // Windscreens attach at exactly the same z as the body top. They do
        // not float above it as in the old screen-space shifted rectangle.
        polygon([cbFL, cbFR, rtFR, rtFL], '#22292e');
        polygon([cbFL, cbRL, rtRL, rtFL], '#161b1f');
        polygon([cbFR, cbRR, rtRR, rtFR], '#1b2227');
        var rearGlass = ctx.createLinearGradient(cbRL.x, cbRL.y, rtRL.x, rtRL.y);
        rearGlass.addColorStop(0, '#070a0c'); rearGlass.addColorStop(1, '#282d33');
        polygon([cbRL, cbRR, rtRR, rtRL], rearGlass);
        rounded([rtFL, rtFR, rtRR, rtRL], rgbaColor(paint, 0.94));
        // Inset panoramic glass, with paint-coloured roof rails and a faint
        // highlight on the rear window (not a raised opaque rectangle).
        var riFL = blend(rtFL, rtFR, 0.13), riFR = blend(rtFR, rtFL, 0.13);
        var riRL = blend(rtRL, rtRR, 0.13), riRR = blend(rtRR, rtRL, 0.13);
        var glass = ctx.createLinearGradient(riFL.x, riFL.y, riRL.x, riRL.y);
        glass.addColorStop(0, '#272f37'); glass.addColorStop(0.55, '#101519');
        glass.addColorStop(1, '#080b0d');
        rounded([riFL, riFR, riRR, riRL], glass);

        // The camera-facing end must be painted after the cabin so the rear
        // bumper/lights sit in FRONT of the window, not behind a roof tile.
        var facingRear = Math.cos(ang) > 0.2;
        var endIndices = facingRear ? [4, 5, 6] : [9, 0, 1];
        var endBottom = [ground[endIndices[0]], ground[endIndices[1]], ground[endIndices[2]]];
        var endTop = [body[endIndices[0]], body[endIndices[1]], body[endIndices[2]]];
        var faceGrad = ctx.createLinearGradient(0, endTop[1].y, 0, endBottom[1].y);
        faceGrad.addColorStop(0, rgbaColor(paint, 0.98));
        faceGrad.addColorStop(1, rgbaColor(paint, 0.45));
        rounded(endBottom.concat(endTop.reverse()), faceGrad);
        var brake = !!(lights && lights.brake), on = !!(lights && lights.on);
        var tailOn = !!(lights && (lights.tail != null ? lights.tail : lights.on));
        var lowBeam = !!(lights && lights.lowBeam);
        var highBeam = !!(lights && lights.highBeam);
        var headlightsOn = !!(lights && (lights.headlights || lowBeam || highBeam || lights.on));
        var reverse = !!(lights && lights.reverse);
        if (facingRear || showBothEnds) {
          for (var side2 = -1; side2 <= 1; side2 += 2) {
            var la = p(rear + 0.04, side2 * half * 0.84, bodyH * 0.78);
            var lb = p(rear + 0.04, side2 * half * 0.39, bodyH * 0.78);
            if (!la || !lb) continue;
            ctx.strokeStyle = brake ? '#ff4337' : (tailOn ? '#b62a25' : '#5d2221');
            ctx.lineWidth = clamp(c.s * (brake ? 0.070 : 0.047), 1, 3.6);
            ctx.shadowBlur = brake ? 8 : (tailOn ? 3 : 0);
            ctx.shadowColor = '#f5352d';
            ctx.beginPath(); ctx.moveTo(la.x, la.y); ctx.lineTo(lb.x, lb.y); ctx.stroke();
          }
          ctx.shadowBlur = 0;
          if (reverse) {
            for (var revSide = -1; revSide <= 1; revSide += 2) {
              var rev = p(rear + 0.03, revSide * half * 0.22, bodyH * 0.58);
              if (!rev) continue;
              ctx.fillStyle = '#fff1cf'; ctx.shadowColor = '#fff1cf'; ctx.shadowBlur = 3;
              ctx.beginPath(); ctx.arc(rev.x, rev.y, clamp(c.s * 0.028, 0.8, 1.8), 0, Math.PI * 2); ctx.fill();
            }
            ctx.shadowBlur = 0;
          }
          var plate = p(rear + 0.03, 0, bodyH * 0.34);
          ctx.fillStyle = '#aab0af';
          ctx.fillRect(plate.x - c.s * 0.13, plate.y - c.s * 0.04,
            c.s * 0.26, c.s * 0.08);
        }
        if ((Math.cos(ang) < -0.2 || showBothEnds) && headlightsOn) {
          var headColor = highBeam ? '#fff2c2' : '#e3e4d7';
          for (var head = -1; head <= 1; head += 2) {
            var hp = p(front - 0.04, head * half * 0.72, bodyH * 0.78);
            if (!hp) continue;
            ctx.fillStyle = headColor;
            ctx.shadowColor = highBeam ? '#fff0b4' : '#ececde';
            ctx.shadowBlur = highBeam ? 9 : (lowBeam || on ? 6 : 4);
            ctx.beginPath(); ctx.arc(hp.x, hp.y, clamp(c.s * 0.065, 1, 3), 0, Math.PI * 2); ctx.fill();
          }
          ctx.shadowBlur = 0;
        }
        if (highlight) {
          ctx.strokeStyle = 'rgba(75,143,228,0.48)'; ctx.lineWidth = 1.1;
          ctx.beginPath();
          for (var oi = 0; oi < ground.length; oi++) {
            if (oi === 0) ctx.moveTo(ground[oi].x, ground[oi].y);
            else ctx.lineTo(ground[oi].x, ground[oi].y);
          }
          ctx.closePath(); ctx.stroke();
        }
      }

      function trafficLightState(light) {
        var name = String(light && light.state || '').toLowerCase();
        if (name.indexOf('red') >= 0) return 'red';
        if (name.indexOf('yellow') >= 0 || name.indexOf('amber') >= 0) return 'yellow';
        if (name.indexOf('green') >= 0) return 'green';
        if (light && valid(light.r) && valid(light.g) && valid(light.b)) {
          if (light.r > 0.8 && light.g < 0.25) return 'red';
          if (light.r > 0.5 && light.g > 0.35) return 'yellow';
          if (light.g > 0.5) return 'green';
        }
        return 'unknown';
      }
      function drawTrafficLightFixture(rel, groundZ, stateName, distance) {
        if (!rel || !valid(rel.x) || !valid(rel.y)
          || rel.y < -8 || rel.y > 150 || Math.abs(rel.x) > 45) return;
        groundZ = valid(groundZ) ? groundZ : 0;
        var foot = point(rel.x, rel.y, groundZ);
        var lower = point(rel.x, rel.y, groundZ + 2.45);
        var upper = point(rel.x, rel.y, groundZ + 4.05);
        if (!foot || !lower || !upper) return;

        var lampR = clamp(upper.s * 0.12, 1.5, 4.8);
        var boxW = lampR * 2.8, boxH = lampR * 6.2;
        var boxX = upper.x - boxW * 0.5;
        var boxY = (lower.y + upper.y) * 0.5 - boxH * 0.5;
        ctx.strokeStyle = 'rgba(76,79,84,0.82)';
        ctx.lineWidth = Math.max(0.8, lampR * 0.32);
        ctx.beginPath(); ctx.moveTo(foot.x, foot.y); ctx.lineTo(foot.x, boxY + boxH); ctx.stroke();
        ctx.fillStyle = '#10151b';
        ctx.fillRect(boxX, boxY, boxW, boxH);
        ctx.strokeStyle = 'rgba(150,165,180,0.82)';
        ctx.lineWidth = Math.max(0.7, lampR * 0.22);
        ctx.strokeRect(boxX, boxY, boxW, boxH);

        var name = String(stateName || 'unknown').toLowerCase();
        var flashing = name.indexOf('flashing') >= 0;
        var flashOn = !flashing || (Date.now() % 1000 < 550);
        var lamps = [
          { key: 'red', y: 1.25, color: '255,55,48' },
          { key: 'yellow', y: 3.1, color: '255,195,45' },
          { key: 'green', y: 4.95, color: '55,225,105' }
        ];
        for (var i = 0; i < lamps.length; i++) {
          var active = name.indexOf(lamps[i].key) >= 0 && flashOn;
          var cx = upper.x, cy = boxY + lamps[i].y * lampR;
          ctx.beginPath(); ctx.arc(cx, cy, lampR * 0.64, 0, Math.PI * 2);
          if (active) {
            ctx.fillStyle = 'rgba(' + lamps[i].color + ',0.98)';
            ctx.shadowColor = 'rgba(' + lamps[i].color + ',0.9)';
            ctx.shadowBlur = lampR * 1.7;
          } else {
            ctx.fillStyle = 'rgba(' + lamps[i].color + ',0.16)';
            ctx.shadowBlur = 0;
          }
          ctx.fill(); ctx.shadowBlur = 0;
        }

        var label = name.indexOf('red') >= 0 && name.indexOf('yellow') >= 0 ? 'RED + YELLOW'
          : name.indexOf('red') >= 0 ? 'RED'
          : (name.indexOf('yellow') >= 0 || name.indexOf('amber') >= 0) ? 'YELLOW'
          : name.indexOf('green') >= 0 ? 'GREEN' : 'UNKNOWN';
        ctx.fillStyle = label === 'RED' || label === 'RED + YELLOW' ? 'rgba(255,105,95,0.98)'
          : label === 'GREEN' ? 'rgba(110,245,145,0.98)'
          : label === 'YELLOW' ? 'rgba(255,215,100,0.98)' : 'rgba(220,225,232,0.9)';
        ctx.font = 'bold ' + Math.max(7, lampR * 1.25) + 'px Arial, sans-serif';
        ctx.textAlign = 'center'; ctx.textBaseline = 'top';
        ctx.fillText(label, upper.x, boxY + boxH + 2);
        if (valid(distance) && distance >= 0) {
          ctx.font = 'bold ' + Math.max(7, lampR * 1.05) + 'px Arial, sans-serif';
          ctx.fillText(Math.round(distance) + ' m', upper.x, boxY + boxH + lampR * 2.0);
        }
        ctx.textAlign = 'left'; ctx.textBaseline = 'alphabetic';
      }
      function drawRoadSign(rel, groundZ, kind, stateName, distance) {
        if (!rel || !valid(rel.x) || !valid(rel.y)
          || rel.y < -8 || rel.y > 150 || Math.abs(rel.x) > 45) return;
        var name = String(stateName || '').toLowerCase();
        var signKind = String(kind || '').toLowerCase();
        var isStop = signKind === 'briefstop' || name.indexOf('basicstop') >= 0
          || name.indexOf('stop') >= 0;
        var isYield = signKind === 'yield' || name.indexOf('yield') >= 0;
        var isSlow = signKind === 'slow' || name.indexOf('slow') >= 0;
        var center = point(rel.x, rel.y, (valid(groundZ) ? groundZ : 0) + 2.35);
        var poleBase = point(rel.x, rel.y, valid(groundZ) ? groundZ : 0);
        if (!center || !poleBase) return;
        var radius = clamp(center.s * 0.16, 5, 11);
        var label = isStop ? 'STOP' : isYield ? 'YIELD' : isSlow ? 'SLOW' : 'SIGN';
        ctx.strokeStyle = 'rgba(86,91,98,0.8)'; ctx.lineWidth = Math.max(0.8, radius * 0.12);
        ctx.beginPath(); ctx.moveTo(poleBase.x, poleBase.y); ctx.lineTo(center.x, center.y + radius); ctx.stroke();
        ctx.beginPath();
        if (isStop) {
          for (var i = 0; i < 8; i++) {
            var a = (i / 8) * Math.PI * 2 + Math.PI / 8;
            var x = center.x + Math.cos(a) * radius, y = center.y + Math.sin(a) * radius;
            if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
          }
          ctx.closePath(); ctx.fillStyle = '#c9232b'; ctx.fill();
          ctx.strokeStyle = '#ffffff'; ctx.lineWidth = Math.max(1, radius * 0.12); ctx.stroke();
        } else if (isYield) {
          ctx.moveTo(center.x, center.y + radius);
          ctx.lineTo(center.x - radius * 0.88, center.y - radius * 0.62);
          ctx.lineTo(center.x + radius * 0.88, center.y - radius * 0.62);
          ctx.closePath(); ctx.fillStyle = '#f4f4f0'; ctx.fill();
          ctx.strokeStyle = '#c9232b'; ctx.lineWidth = Math.max(1.2, radius * 0.2); ctx.stroke();
        } else {
          ctx.moveTo(center.x, center.y - radius);
          ctx.lineTo(center.x + radius, center.y);
          ctx.lineTo(center.x, center.y + radius);
          ctx.lineTo(center.x - radius, center.y);
          ctx.closePath(); ctx.fillStyle = '#e4bd42'; ctx.fill();
          ctx.strokeStyle = '#f7f1da'; ctx.lineWidth = Math.max(0.8, radius * 0.1); ctx.stroke();
        }
        ctx.fillStyle = isStop ? '#ffffff' : '#24272b';
        ctx.font = 'bold ' + Math.max(6, radius * (isYield ? 0.46 : 0.52)) + 'px Arial, sans-serif';
        ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
        ctx.fillText(label, center.x, center.y);
        if (valid(distance) && distance >= 0) {
          ctx.fillStyle = 'rgba(245,247,250,0.94)';
          ctx.font = 'bold ' + Math.max(7, radius * 0.72) + 'px Arial, sans-serif';
          ctx.textBaseline = 'top'; ctx.fillText(Math.round(distance) + ' m', center.x, center.y + radius + 2);
        }
        ctx.textAlign = 'left'; ctx.textBaseline = 'alphabetic';
      }
      function drawTraffic(pose, autopilotSignalWorld, reference) {
        var lights = state.vision_traffic_lights_world || [];
        for (var i = 0; i < lights.length; i++) {
          var light = lights[i];
          if (!valid(light.x) || !valid(light.y)) continue;
          if (autopilotSignalWorld) {
            var dx = light.x - autopilotSignalWorld.x, dy = light.y - autopilotSignalWorld.y;
            if (dx * dx + dy * dy < 9) continue;
          }
          var rel = local(light, pose);
          if (rel.y < 4 || rel.y > 135 || Math.abs(rel.x) > 42) continue;
          var groundZ = valid(light.z) ? light.z - (pose.gz || 0) : 0;
          var hasDirection = valid(light.dirx) && valid(light.diry);
          var dirx = hasDirection ? light.dirx * pose.rx + light.diry * pose.ry : null;
          var diry = hasDirection ? light.dirx * pose.fx + light.diry * pose.fy : null;
          if (!roadLevelMatches(groundZ, rel.x, rel.y, reference)
            || !fixtureDirectionMatches(dirx, diry, rel.x, rel.y, pose, reference)) continue;
          drawTrafficLightFixture(rel, groundZ, trafficLightState(light), null);
        }
      }
      function drawAutopilotSignal(pose, reference) {
        var rel = null, groundZ = 0;
        var worldSignal = state.autopilot_signal_world;
        if (worldSignal && valid(worldSignal.x) && valid(worldSignal.y)) {
          rel = local(worldSignal, pose);
          groundZ = valid(worldSignal.z) ? worldSignal.z - (pose.gz || 0) : 0;
        } else if (state.autopilot_signal_rel && valid(state.autopilot_signal_rel.x)
          && valid(state.autopilot_signal_rel.y)) {
          rel = state.autopilot_signal_rel;
          groundZ = valid(rel.z) ? rel.z : 0;
        }
        if (!rel) return;
        if (!roadLevelMatches(groundZ, rel.x, rel.y, reference)) return;
        var kind = state.autopilot_signal_kind;
        var stateName = state.autopilot_signal_state;
        var name = String(stateName || '').toLowerCase();
        var k = String(kind || '').toLowerCase();
        var isTrafficLight = name.indexOf('trafficlight') >= 0 || k === 'go' || k === 'alert' || k === 'stop';
        if (isTrafficLight) {
          var lightState = stateName;
          if (name.indexOf('red') < 0 && name.indexOf('yellow') < 0 && name.indexOf('green') < 0) {
            lightState = k === 'go' ? 'green' : k === 'alert' ? 'yellow' : k === 'stop' ? 'red' : 'unknown';
          }
          drawTrafficLightFixture(rel, groundZ, lightState, state.autopilot_signal_stopdist);
        } else {
          drawRoadSign(rel, groundZ, kind, stateName, state.autopilot_signal_stopdist);
        }
      }
      function drawSpeedLimitSign() {
        var limit = Number(state.speed_limit);
        if (!valid(limit) || limit <= 0) return;
        var x = 48, y = 48, r = 25;
        ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2);
        ctx.fillStyle = '#f4f5f3'; ctx.fill();
        ctx.strokeStyle = '#d8232a'; ctx.lineWidth = 3.5; ctx.stroke();
        ctx.fillStyle = '#17191c'; ctx.font = 'bold 17px Arial, sans-serif';
        ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
        ctx.fillText(String(Math.round(limit)), x, y + 1);
        ctx.fillStyle = 'rgba(230,235,240,0.9)';
        ctx.font = 'bold 8px Arial, sans-serif'; ctx.textBaseline = 'top';
        ctx.fillText('LIMIT', x, y + r + 3);
        if (state.speed_limit_source) {
          ctx.font = '7px Arial, sans-serif';
          ctx.fillText(String(state.speed_limit_source).toUpperCase(), x, y + r + 12);
        }
        ctx.textAlign = 'left'; ctx.textBaseline = 'alphabetic';
      }
      function drawAutopilotSignalStatus() {
        var rawState = String(state.autopilot_signal_state || '').toLowerCase();
        var kind = String(state.autopilot_signal_kind || '').toLowerCase();
        if (!rawState && !kind) return;
        var label = rawState.indexOf('red') >= 0 && rawState.indexOf('yellow') >= 0 ? 'RED + YELLOW'
          : rawState.indexOf('red') >= 0 ? 'RED'
          : (rawState.indexOf('yellow') >= 0 || kind === 'alert') ? 'YELLOW'
          : (rawState.indexOf('green') >= 0 || kind === 'go') ? 'GREEN'
          : kind === 'briefstop' ? 'STOP'
          : kind === 'yield' ? 'YIELD'
          : kind === 'slow' ? 'SLOW'
          : kind === 'stop' ? 'RED' : 'SIGNAL';
        var distance = Number(state.autopilot_signal_stopdist);
        var text = label + (valid(distance) && distance >= 0 ? ' · ' + Math.round(distance) + ' m' : '');
        var width = clamp(text.length * 7.2 + 18, 72, 220);
        var x = W - width - 12, y = 12, height = 25;
        ctx.fillStyle = 'rgba(17,22,29,0.88)';
        ctx.fillRect(x, y, width, height);
        ctx.strokeStyle = 'rgba(185,198,214,0.6)'; ctx.lineWidth = 1;
        ctx.strokeRect(x, y, width, height);
        ctx.fillStyle = label === 'RED' || label === 'RED + YELLOW' || label === 'STOP'
          ? 'rgba(255,115,105,0.98)' : label === 'GREEN' ? 'rgba(110,245,145,0.98)'
          : label === 'YELLOW' || label === 'YIELD' || label === 'SLOW'
            ? 'rgba(255,215,100,0.98)' : 'rgba(225,232,240,0.95)';
        ctx.font = 'bold 11px Arial, sans-serif';
        ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
        ctx.fillText(text, x + width * 0.5, y + height * 0.5);
        ctx.textAlign = 'left'; ctx.textBaseline = 'alphabetic';
      }
      function drawPedestrians(pose) {
        var peds = state.peds || [];
        for (var i = 0; i < peds.length; i++) {
          var p = peds[i];
          var origin = world(p, newPose || pose);
          var loc = local(origin, pose);
          if (loc.y < 1 || loc.y > 80 || Math.abs(loc.x) > 28) continue;
          var feetZ = valid(p.z) ? p.z - (pose.gz || 0) : 0;
          var feet = point(loc.x, loc.y, feetZ), torso = point(loc.x, loc.y, feetZ + 1.12);
          var head = point(loc.x, loc.y, feetZ + 1.73);
          if (!feet || !head || !torso) continue;
          ctx.fillStyle = 'rgba(173,177,178,0.86)';
          ctx.strokeStyle = ctx.fillStyle; ctx.lineWidth = clamp(head.s * 0.055, 1, 3.8);
          ctx.beginPath(); ctx.arc(head.x, head.y, clamp(head.s * 0.105, 1.3, 5), 0, Math.PI * 2); ctx.fill();
          ctx.beginPath(); ctx.moveTo(torso.x, torso.y); ctx.lineTo(feet.x, feet.y);
          ctx.moveTo(torso.x, torso.y); ctx.lineTo(torso.x - head.s * 0.22, torso.y + head.s * 0.32);
          ctx.moveTo(torso.x, torso.y); ctx.lineTo(torso.x + head.s * 0.22, torso.y + head.s * 0.32); ctx.stroke();
        }
      }
      function drawLidar(pose) {
        var cloud = state.vision_lidar_world || [];
        for (var i = 0; i < cloud.length; i++) {
          var q = local(cloud[i], pose);
          if (q.y < -5 || q.y > 90 || Math.abs(q.x) > 44) continue;
          var p = point(q.x, q.y, clamp(cloud[i].z, 0, 3) * 0.55);
          if (!p || p.x < 0 || p.x > W || p.y < 0 || p.y > H) continue;
          // Neutral curb/wall evidence, not orange blobs obscuring the road.
          ctx.globalAlpha = clamp((cloud[i].z || 0) * 0.17, 0.07, 0.32);
          ctx.fillStyle = cloud[i].z < 0.35 ? '#778085' : '#aaa9a3';
          var size = clamp(p.s * 0.045, 0.6, 2.4);
          ctx.fillRect(p.x, p.y, size, size);
        }
        ctx.globalAlpha = 1;
      }
      function drawFrame(now) {
        if (view.width < 32 || view.height < 32) return;
        var pose = displayPose(now);
        var scale = Math.max(view.width / W, view.height / H);
        // With an unusually wide/short app, keep the entire vehicle in view.
        if (view.width / view.height > 1.9 || view.width / view.height < 1.3) {
          scale = Math.min(view.width / W, view.height / H);
        }
        ctx.setTransform(view.dpr, 0, 0, view.dpr, 0, 0);
        ctx.fillStyle = '#131416';
        ctx.fillRect(0, 0, view.width, view.height);
        ctx.save();
        ctx.translate(view.width * 0.5, view.height * 0.5);
        ctx.scale(scale, scale);
        ctx.translate(-W * 0.5, -H * 0.5);

        // The ground is visible all the way to the top. Dark atmospheric
        // distance replaces the old huge black sky/horizon band.
        ctx.fillStyle = gradient([[0, '#0d0e0f'], [0.2, '#111213'],
          [0.5, '#151618'], [1, '#171819']]);
        ctx.fillRect(0, 0, W, H);

        var laneModel = pathLocal(state.vision_lane_world, pose);
        var lane = laneModel;
        var route = pathLocal(state.vision_route_world, pose);
        var reference = route.length > 1 ? route : laneModel;
        var prepared = prepareRoads(roadData.roads, pose, reference);
        drawNetwork(prepared);
        if (!prepared.length && !(roadData.total || state.autopilot_roads_total)) {
          // No fabricated map. A quiet neutral surface until graph loads.
          ctx.fillStyle = gradient([[0, '#0d0e0f'], [1, '#1a1b1d']]);
          ctx.fillRect(0, H * 0.40, W, H * 0.60);
        }
        var farHaze = ctx.createLinearGradient(0, 20, 0, 125);
        farHaze.addColorStop(0, 'rgba(12,13,14,0.56)');
        farHaze.addColorStop(0.50, 'rgba(12,13,14,0.18)');
        farHaze.addColorStop(1, 'rgba(12,13,14,0)');
        ctx.fillStyle = farHaze; ctx.fillRect(0, 0, W, 125);

        if (lane.length < 2) lane = route;
        if (lane.length < 2) lane = nearestRoadPath(prepared);
        var zones = intersectionZones(prepared, lane);
        if (state.autopilot_active && route.length > 1) {
          routeBand(route, state.lane_width || 3.5);
        }
        drawLaneGuides(laneModel.length >= 2 ? laneModel : null, zones);
        drawLidar(pose);
        drawTraffic(pose, state.autopilot_signal_world, reference);
        drawAutopilotSignal(pose, reference);
        drawPedestrians(pose);

        var carList = [];
        for (var id in newCars) {
          if (!Object.prototype.hasOwnProperty.call(newCars, id)) continue;
          var car = newCars[id], old = oldCars[id], t = pose.alpha;
          var wx = old ? old.x + (car.x - old.x) * t : car.x;
          var wy = old ? old.y + (car.y - old.y) * t : car.y;
          var wz = old && valid(old.z) && valid(car.z)
            ? old.z + (car.z - old.z) * t : car.z;
          var lc = local({x: wx, y: wy}, pose);
          if (lc.y < -10 || lc.y > 125 || Math.abs(lc.x) > 45) continue;
          var hfx = car.fx, hfy = car.fy;
          var angle = Math.atan2(hfx * pose.rx + hfy * pose.ry,
            hfx * pose.fx + hfy * pose.fy);
          carList.push({x: lc.x, y: lc.y, z: wz, angle: angle, car: car});
        }
        carList.sort(function(a, b) { return b.y - a.y; });
        for (var vi = 0; vi < carList.length; vi++) {
          var v = carList[vi];
          var vehicleGroundZ = valid(v.z)
            ? v.z - (Number(v.car.hei) || 1.5) * 0.5 - (pose.gz || 0) : 0;
          drawVehicle(v.x, v.y, v.angle, v.car.len, v.car.wid,
            v.car.hei, v.car.color, {on: v.car.lights, brake: v.car.brake,
              reverse: v.car.reverse}, false, vehicleGroundZ, false);
        }
        var egoLightState = Number(state.ego_lights) || 0;
        var egoLowBeam = Number(state.ego_lowbeam) > 0 || egoLightState === 1;
        var egoHighBeam = Number(state.ego_highbeam) > 0 || egoLightState === 2;
        drawVehicle(0, 0, 0, state.ego_len, state.ego_wid, state.ego_hei,
          state.ego_color, {
            on: egoLowBeam || egoHighBeam,
            tail: egoLightState > 0,
            lowBeam: egoLowBeam,
            highBeam: egoHighBeam,
            headlights: egoLowBeam || egoHighBeam,
            brake: Number(state.ego_brakelights) > 0 || Number(state.ego_brake) > 0.05,
            reverse: state.ego_reverse === true || Number(state.ego_reverse) > 0 || state.reverse_gear === true
          }, false, 0, true);
        drawSpeedLimitSign();
        drawAutopilotSignalStatus();
        ctx.restore();
      }

      function syncSize() {
        var width = canvas.clientWidth, height = canvas.clientHeight;
        if (width < 32 || height < 32) return;
        var dpr = clamp(window.devicePixelRatio || 1, 1, 2);
        var pxWidth = Math.round(width * dpr), pxHeight = Math.round(height * dpr);
        if (canvas.width !== pxWidth || canvas.height !== pxHeight) {
          canvas.width = pxWidth; canvas.height = pxHeight;
        }
        view.width = width; view.height = height; view.dpr = dpr;
      }
      function syncVehicleRenderRect() {
        if (disposed || !canvas || !canvas.getBoundingClientRect) return;
        var bounds = canvas.getBoundingClientRect();
        var x = bounds.left, y = bounds.top, width = bounds.width, height = bounds.height;
        if (width < 32 || height < 32) {
          x = y = width = height = 0;
        } else {
          var aspect = W / H;
          if (width / height > aspect) {
            var fittedWidth = height * aspect;
            x += (width - fittedWidth) * 0.5;
            width = fittedWidth;
          } else {
            var fittedHeight = width / aspect;
            y += (height - fittedHeight) * 0.5;
            height = fittedHeight;
          }
          var dpr = clamp(window.devicePixelRatio || 1, 1, 2);
          x = Math.round(x * dpr); y = Math.round(y * dpr);
          width = Math.round(width * dpr); height = Math.round(height * dpr);
        }
        var signature = [x, y, width, height].join(',');
        var now = Date.now();
        if (signature === lastVehicleRect && now - lastVehicleRectSentAt < 500) return;
        lastVehicleRect = signature;
        lastVehicleRectSentAt = now;
        try {
          bngApi.engineLua('extensions.driver_assistance_angelo234.setAutopilotVisionViewRect(' +
            x + ',' + y + ',' + width + ',' + height + ')');
        } catch (e) { /* the extension may still be loading */ }
      }
      function renderLoop(now) {
        if (disposed) return;
        if (now - lastDraw > 32) {
          syncSize();
          drawFrame(now);
          lastDraw = now;
        }
        raf = window.requestAnimationFrame(renderLoop);
      }

      function receive(raw) {
        var data;
        try { data = typeof raw === 'string' ? JSON.parse(raw) : raw; }
        catch (e) { return false; }
        if (!data || typeof data !== 'object' || Array.isArray(data)
          || (!data.vision_pose && !data.ego_color && !valid(data.speed))) return false;
        var pose = normalizedPose(data.vision_pose);
        if (pose) {
          var now = (window.performance && performance.now) ? performance.now() : Date.now();
          var jumped = newPose && (Math.abs(pose.x - newPose.x) > 25 ||
            Math.abs(pose.y - newPose.y) > 25 ||
            pose.fx * newPose.fx + pose.fy * newPose.fy < 0.25);
          if (jumped) { oldPose = null; oldCars = {}; }
          else { oldPose = newPose; oldCars = newCars; }
          if (poseReceivedAt && !jumped) poseInterval = clamp(now - poseReceivedAt, 75, 220);
          poseReceivedAt = now;
          newPose = pose;
          newCars = {};
          var cars = data.nearby_vehicles || [];
          for (var i = 0; i < cars.length; i++) {
            var v = cars[i];
            if (!valid(v.x) || !valid(v.y)) continue;
            var wp = world(v, pose);
            newCars[String(v.id != null ? v.id : i)] = {
              x: wp.x, y: wp.y, z: valid(v.z) ? v.z : null,
              fx: pose.fx * (valid(v.heading) ? v.heading : 1) +
                pose.rx * (valid(v.hl) ? v.hl : 0),
              fy: pose.fy * (valid(v.heading) ? v.heading : 1) +
                pose.ry * (valid(v.hl) ? v.hl : 0),
              len: v.len, wid: v.wid, hei: v.hei, color: v.color,
              lights: !!v.lights, brake: !!v.brake, reverse: !!v.reverse
            };
          }
        }
        state = data;
        canvas.title = 'ADAS+ Autopilot Vision: ' + (roadData.count || 0) +
          ' nearby roads / ' + (roadData.total || data.autopilot_roads_total || 0) + ' map links' +
          (valid(data.speed) ? ' / ' + Math.round(data.speed) + ' km/h' : '') +
          (data.vision_vehicle_layer_active === true ? ' / native vehicle mesh'
            : data.vision_vehicle_layer_reason ? ' / polygon fallback: ' + data.vision_vehicle_layer_reason : '') +
          (roadData.error || data.autopilot_roads_error
            ? ' (' + (roadData.error || data.autopilot_roads_error) + ')' : '');
        return true;
      }
      function safeReceive(data) {
        // messageFromEngine may pass either the raw status or a {source,data}
        // envelope. Accept either shape; source names vary across UI bridges.
        for (var depth = 0; depth < 3 && data && typeof data === 'object'
          && Object.prototype.hasOwnProperty.call(data, 'data'); depth++) {
          data = data.data;
        }
        if (typeof data === 'string' && data.indexOf('error') === 0) return false;
        return receive(data);
      }
      function receiveRoadData(raw) {
        var data;
        try { data = typeof raw === 'string' ? JSON.parse(raw) : raw; }
        catch (e) { return; }
        if (!data || typeof data !== 'object' || !Array.isArray(data.roads)) return;
        roadData = {roads: data.roads, count: data.count || data.roads.length,
          total: data.total || 0, error: data.error || null};
      }
      var unbind = $scope.$on('messageFromEngine', function (event, payload) {
        if (!payload) return;
        if (safeReceive(payload)) lastMessageAt = Date.now();
      });

      function poll() {
        if (disposed || statusPollInFlight) return;
        statusPollInFlight = true;
        var requestId = ++statusPollSeq;
        statusPollTimeout = setTimeout(function () {
          if (requestId !== statusPollSeq) return;
          statusPollInFlight = false;
          statusPollTimeout = null;
        }, 1500);
        try {
          bngApi.engineLua('extensions.driver_assistance_angelo234.getADASStatus()', function (data) {
            if (requestId !== statusPollSeq) return;
            statusPollInFlight = false;
            if (statusPollTimeout) clearTimeout(statusPollTimeout);
            statusPollTimeout = null;
            if (!disposed) safeReceive(data);
          });
        } catch (e) {
          if (requestId === statusPollSeq) {
            statusPollInFlight = false;
            if (statusPollTimeout) clearTimeout(statusPollTimeout);
            statusPollTimeout = null;
          }
        }
      }
      function pollRoads() {
        if (disposed) return;
        bngApi.engineLua('extensions.driver_assistance_angelo234.getADASVisionRoadData()', function (data) {
          if (disposed) return;
          receiveRoadData(data);
          // This is the comparatively large static-map payload. Five requests
          // per second are enough; ego motion is interpolated every frame.
          roadTimer = setTimeout(pollRoads, 450);
        });
      }
      function probe() {
        if (disposed) return;
        bngApi.engineLua('(extensions.driver_assistance_angelo234 or {}).getADASStatus ~= nil', function (present) {
          if (disposed) return;
          // Keep engine messages as the fast path, but poll at a bounded rate
          // whenever that stream goes quiet. This prevents a frozen canvas if
          // the UI message bridge drops/bypasses messageFromEngine broadcasts.
          if (present === true) {
            poll();
            pollRoads();
            statusTimer = setInterval(function () {
              if (!lastMessageAt || Date.now() - lastMessageAt > 300) poll();
            }, 180);
          }
          else probeTimer = setTimeout(probe, 1000);
        });
      }
      if (window.ResizeObserver) {
        resizeObserver = new window.ResizeObserver(syncSize);
        resizeObserver.observe(canvas);
      }
      window.addEventListener('resize', syncSize);
      window.addEventListener('resize', syncVehicleRenderRect);
      syncSize();
      syncVehicleRenderRect();
      vehicleRectTimer = setInterval(syncVehicleRenderRect, 250);
      raf = window.requestAnimationFrame(renderLoop);
      probeTimer = setTimeout(probe, 200);
      $scope.$on('$destroy', function () {
        disposed = true;
        if (roadTimer) clearTimeout(roadTimer);
        if (probeTimer) clearTimeout(probeTimer);
        if (statusTimer) clearInterval(statusTimer);
        if (statusPollTimeout) clearTimeout(statusPollTimeout);
        if (vehicleRectTimer) clearInterval(vehicleRectTimer);
        statusPollSeq++;
        statusPollInFlight = false;
        if (raf) window.cancelAnimationFrame(raf);
        if (resizeObserver) resizeObserver.disconnect();
        if (typeof unbind === 'function') unbind();
        window.removeEventListener('resize', syncSize);
        window.removeEventListener('resize', syncVehicleRenderRect);
        try {
          bngApi.engineLua('extensions.driver_assistance_angelo234.setAutopilotVisionViewRect(0,0,0,0)');
        } catch (e) { /* game instance may already be stopping */ }
      });
    }]
  };
}]);
