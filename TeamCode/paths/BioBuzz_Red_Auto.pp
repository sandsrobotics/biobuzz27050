{
  "version": "1.5.0",
  "startPoint": { "x": 59.25, "y": 14, "headingDeg": 90, "name": "Red auto start · Far Hive side", "locked": true },
  "lines": [
    { "id": "red-garden-entry", "kind": "atomic", "name": "Garden entry", "endPoint": { "x": 59.25, "y": 20, "name": "Garden entry" }, "controlPoints": [], "heading": { "type": "linear", "startDeg": 90, "endDeg": 180 }, "color": "#ef4444", "locked": false },
    { "id": "red-garden-curve", "kind": "atomic", "name": "Garden sweep curve", "endPoint": { "x": 50.25, "y": 10, "name": "Garden sweep curve end" }, "controlPoints": [{ "x": 59.25, "y": 10 }], "heading": { "type": "constant", "degrees": 180 }, "color": "#f97316", "locked": false },
    { "id": "red-garden-line", "kind": "atomic", "name": "Garden sweep line", "endPoint": { "x": 11.5, "y": 10, "name": "Garden sweep end" }, "controlPoints": [], "heading": { "type": "constant", "degrees": 180 }, "color": "#f97316", "locked": false, "waitAfterMs": 2000, "waitAfterName": "Garden dwell · intake ON" },
    { "id": "red-far-hive-approach", "kind": "atomic", "name": "Far Hive approach", "endPoint": { "x": 20, "y": 14, "name": "Hive approach" }, "controlPoints": [], "heading": { "type": "constant", "degrees": 180 }, "color": "#f97316", "locked": false },
    { "id": "red-far-hive-curve", "kind": "atomic", "name": "Far Hive curve", "endPoint": { "x": 59.25, "y": 126, "name": "Far Hive standoff" }, "controlPoints": [{ "x": 20, "y": 126 }], "heading": { "type": "linear", "startDeg": 180, "endDeg": 270 }, "color": "#f97316", "locked": false, "waitAfterMs": 1500, "waitAfterName": "Far Hive shot · 1.5 s" },
    { "id": "red-loading-zone", "kind": "atomic", "name": "Loading Zone", "endPoint": { "x": 18, "y": 108, "name": "Loading Zone" }, "controlPoints": [{ "x": 20, "y": 126 }], "heading": { "type": "linear", "startDeg": 270, "endDeg": 180 }, "color": "#a855f7", "locked": false, "waitAfterMs": 1000, "waitAfterName": "Loading wait · intake ON" },
    { "id": "red-left-flower-entry", "kind": "atomic", "name": "Left flower turn", "endPoint": { "x": 20, "y": 108, "name": "Left lane" }, "controlPoints": [], "heading": { "type": "linear", "startDeg": 180, "endDeg": 270 }, "color": "#ef4444", "locked": false },
    { "id": "red-left-flower-lane", "kind": "atomic", "name": "Left flower lane", "endPoint": { "x": 20, "y": 48, "name": "Left flower lane end" }, "controlPoints": [], "heading": { "type": "constant", "degrees": 270 }, "color": "#ef4444", "locked": false },
    { "id": "red-left-flower-approach", "kind": "atomic", "name": "Left flower approach", "endPoint": { "x": 18, "y": 48, "name": "Left flower" }, "controlPoints": [], "heading": { "type": "linear", "startDeg": 270, "endDeg": 180 }, "color": "#ef4444", "locked": false, "waitAfterMs": 1750, "waitAfterName": "Place 0.75 s, then collect 1 s" },
    { "id": "red-rear-flower-turn", "kind": "atomic", "name": "Rear flower turn", "endPoint": { "x": 20, "y": 48, "name": "Rear lane" }, "controlPoints": [], "heading": { "type": "linear", "startDeg": 180, "endDeg": 90 }, "color": "#f97316", "locked": false },
    { "id": "red-rear-flower-curve", "kind": "atomic", "name": "Rear flower curve", "endPoint": { "x": 48, "y": 126, "name": "Rear flower" }, "controlPoints": [{ "x": 20, "y": 126 }], "heading": { "type": "linear", "startDeg": 90, "endDeg": 90 }, "color": "#f97316", "locked": false, "waitAfterMs": 1750, "waitAfterName": "Place 0.75 s, then collect 1 s" },
    { "id": "red-near-hive-turn", "kind": "atomic", "name": "Near Hive turn", "endPoint": { "x": 20, "y": 112, "name": "Near Hive corner" }, "controlPoints": [{ "x": 20, "y": 126 }], "heading": { "type": "linear", "startDeg": 90, "endDeg": 269 }, "color": "#f97316", "locked": false },
    { "id": "red-near-hive-curve", "kind": "atomic", "name": "Near Hive curve", "endPoint": { "x": 59.25, "y": 18, "name": "Near Hive standoff" }, "controlPoints": [{ "x": 20, "y": 14 }], "heading": { "type": "linear", "startDeg": 269, "endDeg": 90 }, "color": "#f97316", "locked": false, "waitAfterMs": 1500, "waitAfterName": "Near Hive shot · 1.5 s" },
    { "id": "red-park", "kind": "atomic", "name": "Park · nominal finish", "endPoint": { "x": 18, "y": 108, "name": "Human Player Loading Zone" }, "controlPoints": [{ "x": 20, "y": 14 }], "heading": { "type": "linear", "startDeg": 90, "endDeg": 180 }, "color": "#22c55e", "locked": false }
  ],
  "shapes": [],
  "sequence": [
    { "kind": "path", "lineId": "red-garden-entry" }, { "kind": "path", "lineId": "red-garden-curve" }, { "kind": "path", "lineId": "red-garden-line" },
    { "kind": "path", "lineId": "red-far-hive-approach" }, { "kind": "path", "lineId": "red-far-hive-curve" }, { "kind": "path", "lineId": "red-loading-zone" },
    { "kind": "path", "lineId": "red-left-flower-entry" }, { "kind": "path", "lineId": "red-left-flower-lane" }, { "kind": "path", "lineId": "red-left-flower-approach" },
    { "kind": "path", "lineId": "red-rear-flower-turn" }, { "kind": "path", "lineId": "red-rear-flower-curve" },
    { "kind": "path", "lineId": "red-near-hive-turn" }, { "kind": "path", "lineId": "red-near-hive-curve" }, { "kind": "path", "lineId": "red-park" }
  ],
  "activePaths": ["red-garden-entry", "red-garden-curve", "red-garden-line", "red-far-hive-approach", "red-far-hive-curve", "red-loading-zone", "red-left-flower-entry", "red-left-flower-lane", "red-left-flower-approach", "red-rear-flower-turn", "red-rear-flower-curve", "red-near-hive-turn", "red-near-hive-curve", "red-park"],
  "fieldPoints": [],
  "settings": { "xVelocity": 40, "yVelocity": 40, "aVelocity": 3.141592653589793, "kFriction": 0.1, "rWidth": 18, "rHeight": 18, "safetyMargin": 1, "maxVelocity": 30, "maxAcceleration": 24, "maxDeceleration": 24, "fieldMap": "biobuzz.webp", "showGhostPaths": false, "showOnionLayers": true, "onionLayerSpacing": 6, "onionColor": "#ef4444", "showHeadingArrow": true, "showCurrentTValue": false, "pathOpacity": 1 }
}
