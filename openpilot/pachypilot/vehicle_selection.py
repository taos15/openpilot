from collections.abc import Collection

from openpilot.common.swaglog import cloudlog

SELECTED_VEHICLE_PARAM = "PachyPilotSelectedVehicle"


def get_selected_vehicle(params, valid_vehicles: Collection[str]) -> str | None:
  """Return a canonical manual platform ID, or None for normal auto-detection."""
  selected = params.get(SELECTED_VEHICLE_PARAM)
  if selected is None or not selected.strip():
    return None

  selected = selected.strip()
  if selected not in valid_vehicles:
    cloudlog.warning({
      "event": "pachypilot vehicle selection ignored",
      "reason": "unknown platform",
      "requested_vehicle": selected,
    })
    return None

  return selected
