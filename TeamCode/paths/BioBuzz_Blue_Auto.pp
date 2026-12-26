{
  "version": "1.5.0",
  "startPoint": {
    "x": 91.0,
    "y": 135.0,
    "headingDeg": 270,
    "name": "BLUE auto start (SHOOT the 4 preloads here first, into the NEAR cell = tip 1)",
    "locked": true
  },
  "lines": [
    {
      "id": "blue-to-garden",
      "kind": "atomic",
      "name": "To garden (curve)",
      "endPoint": {
        "x": 116.0,
        "y": 134.7,
        "name": "To garden (curve)"
      },
      "controlPoints": [
        {
          "x": 94.0,
          "y": 122.0
        },
        {
          "x": 104.0,
          "y": 135.0
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 270,
        "endDeg": 0
      },
      "color": "#3b82f6",
      "locked": false
    },
    {
      "id": "blue-into-garden",
      "kind": "atomic",
      "name": "Into garden (intake ON)",
      "endPoint": {
        "x": 133.5,
        "y": 134.7,
        "name": "Into garden (intake ON)"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 0,
        "endDeg": 0
      },
      "color": "#f97316",
      "locked": false,
      "waitAfterMs": 300,
      "waitAfterName": "Garden dwell, intake ON (AutoConfig.GARDEN_DWELL_SECONDS)"
    },
    {
      "id": "blue-garden-to-far",
      "kind": "atomic",
      "name": "Garden to far spot (curve)",
      "endPoint": {
        "x": 96.7,
        "y": 26.0,
        "name": "Garden to far spot (curve)"
      },
      "controlPoints": [
        {
          "x": 110.0,
          "y": 114.0
        },
        {
          "x": 128.0,
          "y": 44.0
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 0,
        "endDeg": 160
      },
      "color": "#f97316",
      "locked": false,
      "waitAfterMs": 2000,
      "waitAfterName": "SHOOT garden load into the FAR cell (feed 2.0 s)"
    },
    {
      "id": "blue-into-flower",
      "kind": "atomic",
      "name": "Into rear flower (intake ON)",
      "endPoint": {
        "x": 96.7,
        "y": 15.5,
        "name": "Into rear flower (intake ON)"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 160,
        "endDeg": 270
      },
      "color": "#a855f7",
      "locked": false,
      "waitAfterMs": 900,
      "waitAfterName": "Flower dwell, intake ON (AutoConfig.FLOWER_DWELL_SECONDS)"
    },
    {
      "id": "blue-flower-to-far",
      "kind": "atomic",
      "name": "Back to far spot",
      "endPoint": {
        "x": 96.7,
        "y": 26.0,
        "name": "Back to far spot"
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 270,
        "endDeg": 160
      },
      "color": "#a855f7",
      "locked": false,
      "waitAfterMs": 2000,
      "waitAfterName": "SHOOT flower load into the FAR cell (feed 2.0 s) = tip 2"
    },
    {
      "id": "blue-park",
      "kind": "atomic",
      "name": "Park in the loading zone (curve)",
      "endPoint": {
        "x": 127.0,
        "y": 38.0,
        "name": "Park in the loading zone (curve)"
      },
      "controlPoints": [
        {
          "x": 114.0,
          "y": 32.0
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 160,
        "endDeg": 270
      },
      "color": "#22c55e",
      "locked": false
    }
  ],
  "shapes": [],
  "sequence": [
    {
      "kind": "path",
      "lineId": "blue-to-garden"
    },
    {
      "kind": "path",
      "lineId": "blue-into-garden"
    },
    {
      "kind": "path",
      "lineId": "blue-garden-to-far"
    },
    {
      "kind": "path",
      "lineId": "blue-into-flower"
    },
    {
      "kind": "path",
      "lineId": "blue-flower-to-far"
    },
    {
      "kind": "path",
      "lineId": "blue-park"
    }
  ],
  "activePaths": [
    "blue-to-garden",
    "blue-into-garden",
    "blue-garden-to-far",
    "blue-into-flower",
    "blue-flower-to-far",
    "blue-park"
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
    "onionColor": "#3b82f6",
    "showHeadingArrow": true,
    "showCurrentTValue": false,
    "pathOpacity": 1
  }
}
