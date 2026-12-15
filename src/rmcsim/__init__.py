"""rmcsim: interactive 3D digital twin of the RRP arm modelled by :mod:`rmc`.

Layers (dependencies point downwards; nothing here re-implements robotics
maths, everything is delegated to :mod:`rmc`):

* :mod:`rmcsim.config`    joint specification, limits (provisional, editable)
* :mod:`rmcsim.targets`   IK classification, workspace sampling, iterative IK
* :mod:`rmcsim.motion`    planning of joint / Cartesian moves into timelines
* :mod:`rmcsim.hal`       hardware abstraction (driver protocol + virtual driver)
* :mod:`rmcsim.program`   student-program runner (the ``arm`` API, tracing)
* :mod:`rmcsim.challenges` educational activities and automatic checks
* :mod:`rmcsim.scene`     geometry/DH description sent to the 3D front end
* :mod:`rmcsim.server`    local HTTP server + static web front end
"""

__version__ = "0.1.0"
