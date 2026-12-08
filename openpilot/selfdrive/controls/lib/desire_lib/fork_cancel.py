from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT


class ForkCancel:
  """Remember an EV4 driver veto across navigation and lamp requests for the same exit."""
  def __init__(self):
    self.side = BLINKER_NONE
    self.tail = BLINKER_NONE
    self.fork = BLINKER_NONE
    self.distance = None
    self.dark_since = None
    self.nav_canceled = False
    self.released = False

  def update(self, nav, cs, active, valid, fresh_driver, stalk, lamp, commanded, now):
    if not active:
      self.__init__()
      return
    if valid:
      instruction = getattr(nav, 'xTurnInfo', -1)
      fork = {3: BLINKER_LEFT, 4: BLINKER_RIGHT}.get(instruction, BLINKER_NONE)
      distance = getattr(nav, 'xDistToTurn', 0)
      # The next exit can be on the same side. Require a substantial distance reset.
      if fork != self.fork or (self.distance is not None and distance > self.distance + 100):
        self.side = BLINKER_NONE
        self.nav_canceled = False
        self.dark_since = None
      self.fork, self.distance = fork, distance
      canceled = nav.atcType in ('fork left canceled', 'fork right canceled')
      if canceled and not self.nav_canceled and self.opposed(cs, fork):
        self.cancel(fork, lamp)
        self.nav_canceled = True
      if not canceled:
        self.nav_canceled = False
    if not fresh_driver:
      self.dark_since = None
      return
    if lamp != self.tail or stalk == self.tail:
      self.tail = BLINKER_NONE
    if not self.side:
      return
    # A lamp lit by our own request is feedback. Keep it masked until it goes dark,
    # even if navigation switches to the next maneuver while it is still lit.
    new_lamp = lamp == self.side and self.tail != lamp and self.released and not (commanded & lamp)
    if stalk == self.side or (new_lamp and (not cs.steeringPressed or not self.nav_canceled)):
      self.side = self.tail = BLINKER_NONE
    elif lamp == self.side:
      self.tail = self.side
    if lamp or cs.steeringPressed:
      self.dark_since = None
    elif self.dark_since is None:
      self.dark_since = now
    elif now - self.dark_since >= 0.5:
      self.released = True

  @staticmethod
  def opposed(cs, side):
    return cs.steeringPressed and ((side == BLINKER_LEFT and cs.steeringTorque < 0) or
                                   (side == BLINKER_RIGHT and cs.steeringTorque > 0))

  def cancel(self, side, lamp):
    if side and side == self.fork and self.distance is not None and 0 < self.distance <= 2000:
      self.released = False
      self.side = side
      self.dark_since = None
      if lamp == side:
        self.tail = side
