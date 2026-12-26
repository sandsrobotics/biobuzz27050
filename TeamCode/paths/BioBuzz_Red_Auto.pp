{
  "version": "1.5.0",
  "startPoint": {
    "x": 53,
    "y": 9,
    "headingDeg": 90,
    "name": "RED auto start (53,9,90): shoot preload, drive straight out from wall, turn to 180, then garden.",
    "locked": true
  },
  "lines": [
    {
      "id": "red-preload-shot",
      "kind": "atomic",
      "name": "SHOOT 4 PRELOADS into near HIVE at 1675 RPM (stationary)",
      "endPoint": {
        "x": 53,
        "y": 9,
        "name": "Preload shot at start"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 90,
        "endDeg": 90
      },
      "color": "#eab308",
      "locked": false,
      "waitAfterMs": 2000,
      "waitAfterName": "Feed preload for 2.0 s after flywheel is ready"
    },
    {
      "id": "red-clear-wall",
      "kind": "atomic",
      "name": "Drive straight forward clear of wall (heading 90)",
      "endPoint": {
        "x": 53,
        "y": 14,
        "name": "Wall-clear point"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 90,
        "endDeg": 90
      },
      "color": "#eab308",
      "locked": false
    },
    {
      "id": "red-turn-garden",
      "kind": "atomic",
      "name": "Turn left in place to heading 180 toward garden",
      "endPoint": {
        "x": 53,
        "y": 14,
        "name": "Turn at wall-clear point"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 90,
        "endDeg": 180
      },
      "color": "#eab308",
      "locked": false
    },
    {
      "id": "red-to-garden",
      "kind": "atomic",
      "name": "To garden (curve after wall-clear and turn)",
      "endPoint": {
        "x": 27.7855,
        "y": 12.4202,
        "name": "Garden lineup"
      },
      "controlPoints": [
        {
          "x": 54.8986,
          "y": 28.923
        },
        {
          "x": 31.7302,
          "y": 19.048
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 180,
        "endDeg": 180
      },
      "color": "#ef4444",
      "locked": false
    },
    {
      "id": "red-into-garden",
      "kind": "atomic",
      "name": "Into garden (intake ON)",
      "endPoint": {
        "x": 12,
        "y": 14,
        "name": "Garden pickup (12,14; clear of wall)"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 180,
        "endDeg": 180
      },
      "color": "#f97316",
      "locked": false,
      "waitAfterMs": 300,
      "waitAfterName": "Garden dwell, intake ON (0.3 s)"
    },
    {
      "id": "red-garden-to-far",
      "kind": "atomic",
      "name": "Garden to far spot (curve)",
      "endPoint": {
        "x": 47.3,
        "y": 118,
        "name": "Far HIVE shot spot"
      },
      "controlPoints": [
        {
          "x": 34,
          "y": 30
        },
        {
          "x": 16,
          "y": 100
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 180,
        "endDeg": 285
      },
      "color": "#f97316",
      "locked": false,
      "waitAfterMs": 2500,
      "waitAfterName": "SHOOT garden load at 1675 RPM (2.0 s feed), then lower flower arm (0.5 s)"
    },
    {
      "id": "red-into-flower",
      "kind": "atomic",
      "name": "Into rear flower (intake ON; arm down)",
      "endPoint": {
        "x": 47.3,
        "y": 128.5,
        "name": "Rear flower pickup"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 285,
        "endDeg": 90
      },
      "color": "#a855f7",
      "locked": false,
      "waitAfterMs": 900,
      "waitAfterName": "Flower dwell, intake ON (0.9 s)"
    },
    {
      "id": "red-raise-flower-arm",
      "kind": "atomic",
      "name": "Raise rear flower arm in place",
      "endPoint": {
        "x": 47.3,
        "y": 128.5,
        "name": "Raise flower arm"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 90,
        "endDeg": 90
      },
      "color": "#eab308",
      "locked": false,
      "waitAfterMs": 500,
      "waitAfterName": "Raise flower arm for 0.5 s"
    },
    {
      "id": "red-flower-to-far",
      "kind": "atomic",
      "name": "Back to far spot",
      "endPoint": {
        "x": 47.3,
        "y": 118,
        "name": "Far HIVE shot spot"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 90,
        "endDeg": 280
      },
      "color": "#a855f7",
      "locked": false,
      "waitAfterMs": 2000,
      "waitAfterName": "SHOOT flower load at 1675 RPM (2.0 s feed)"
    },
    {
      "id": "red-hive-watch",
      "kind": "atomic",
      "name": "HIVE settle before park (camera present only)",
      "endPoint": {
        "x": 47.3,
        "y": 118,
        "name": "Far spot; HIVE watch"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 280,
        "endDeg": 280
      },
      "color": "#eab308",
      "locked": false,
      "waitAfterMs": 500,
      "waitAfterName": "Wait 0.5 s only when HIVE camera is present"
    },
    {
      "id": "red-park",
      "kind": "atomic",
      "name": "Park in the loading zone at (11.9421,105.527)",
      "endPoint": {
        "x": 11.9421,
        "y": 105.527,
        "name": "Loading zone park"
      },
      "controlPoints": [
        {
          "x": 30,
          "y": 112
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 280,
        "endDeg": 90
      },
      "color": "#22c55e",
      "locked": false
    }
  ],
  "shapes": [],
  "sequence": [
    {
      "kind": "path",
      "lineId": "red-preload-shot"
    },
    {
      "kind": "path",
      "lineId": "red-clear-wall"
    },
    {
      "kind": "path",
      "lineId": "red-turn-garden"
    },
    {
      "kind": "path",
      "lineId": "red-to-garden"
    },
    {
      "kind": "path",
      "lineId": "red-into-garden"
    },
    {
      "kind": "path",
      "lineId": "red-garden-to-far"
    },
    {
      "kind": "path",
      "lineId": "red-into-flower"
    },
    {
      "kind": "path",
      "lineId": "red-raise-flower-arm"
    },
    {
      "kind": "path",
      "lineId": "red-flower-to-far"
    },
    {
      "kind": "path",
      "lineId": "red-hive-watch"
    },
    {
      "kind": "path",
      "lineId": "red-park"
    }
  ],
  "activePaths": [
    "red-preload-shot",
    "red-clear-wall",
    "red-turn-garden",
    "red-to-garden",
    "red-into-garden",
    "red-garden-to-far",
    "red-into-flower",
    "red-raise-flower-arm",
    "red-flower-to-far",
    "red-hive-watch",
    "red-park"
  ],
  "fieldPoints": [],
  "settings": {
    "xVelocity": 40,
    "yVelocity": 40,
    "aVelocity": 3.141592653589793,
    "kFriction": 0.1,
    "rWidth": 18,
    "rHeight": 18,
    "safetyMargin": 1,
    "maxVelocity": 45,
    "maxAcceleration": 30,
    "maxDeceleration": 35,
    "fieldMap": "biobuzz.webp",
    "showGhostPaths": false,
    "showOnionLayers": true,
    "onionLayerSpacing": 6,
    "onionColor": "#ef4444",
    "showHeadingArrow": true,
    "showCurrentTValue": false,
    "pathOpacity": 1
  }
}
