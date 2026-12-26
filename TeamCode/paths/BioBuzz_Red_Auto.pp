{
  "version": "1.5.0",
  "startPoint": {
    "x": 53,
    "y": 9,
    "headingDeg": 90,
    "name": "RED auto start (SHOOT the 4 preloads here first, into the NEAR cell = tip 1)",
    "locked": true
  },
  "lines": [
    {
      "id": "red-to-garden",
      "kind": "atomic",
      "name": "To garden (curve)",
      "endPoint": {
        "x": 28,
        "y": 9.3,
        "name": "To garden (curve)"
      },
      "controlPoints": [
        {
          "x": 50,
          "y": 22
        },
        {
          "x": 40,
          "y": 9
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 90,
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
        "x": 10.5,
        "y": 9.3,
        "name": "Into garden (intake ON)"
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
      "waitAfterName": "Garden dwell, intake ON (AutoConfig.GARDEN_DWELL_SECONDS)"
    },
    {
      "id": "red-garden-to-far",
      "kind": "atomic",
      "name": "Garden to far spot (curve)",
      "endPoint": {
        "x": 47.3,
        "y": 118,
        "name": "Garden to far spot (curve)"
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
        "endDeg": 340
      },
      "color": "#f97316",
      "locked": false,
      "waitAfterMs": 2000,
      "waitAfterName": "SHOOT garden load into the FAR cell (feed 2.0 s)"
    },
    {
      "id": "red-into-flower",
      "kind": "atomic",
      "name": "Into rear flower (intake ON)",
      "endPoint": {
        "x": 47.3,
        "y": 128.5,
        "name": "Into rear flower (intake ON)"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 340,
        "endDeg": 90
      },
      "color": "#a855f7",
      "locked": false,
      "waitAfterMs": 900,
      "waitAfterName": "Flower dwell, intake ON (AutoConfig.FLOWER_DWELL_SECONDS)"
    },
    {
      "id": "red-flower-to-far",
      "kind": "atomic",
      "name": "Back to far spot",
      "endPoint": {
        "x": 47.3,
        "y": 118,
        "name": "Back to far spot"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 90,
        "endDeg": 340
      },
      "color": "#a855f7",
      "locked": false,
      "waitAfterMs": 2000,
      "waitAfterName": "SHOOT flower load into the FAR cell (feed 2.0 s) = tip 2"
    },
    {
      "id": "red-park",
      "kind": "atomic",
      "name": "Park in the loading zone (curve)",
      "endPoint": {
        "x": 17,
        "y": 106,
        "name": "Park in the loading zone (curve)"
      },
      "controlPoints": [
        {
          "x": 30,
          "y": 112
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 340,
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
      "lineId": "red-flower-to-far"
    },
    {
      "kind": "path",
      "lineId": "red-park"
    }
  ],
  "activePaths": [
    "red-to-garden",
    "red-into-garden",
    "red-garden-to-far",
    "red-into-flower",
    "red-flower-to-far",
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
