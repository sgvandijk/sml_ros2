^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package sml_ros2
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.3.0 (2027-01-01)
------------------
* Run timers and timeouts on a steady clock unless the node uses simulated time
* Send feedback published while a goal is being accepted, instead of dropping it
* Fix a node that froze when its machine reacted to a rejected goal by sending another one
* Let calls and goals wait for their server, with ``set_server_timeout``
* Add ``ActionTrigger::request_cancel``, which reports how the goal ended
* Publish on ``~/state_machine/state`` and ``~/state_machine/diagram`` by default, and serve ``~/state_machine/describe``. These were ``~/state``, ``~/diagram`` and ``~/describe``, which clashed with topics of nodes themselves.
* Rename ``introspection.hpp`` to ``inspection.hpp`` and ``dump.hpp`` to ``diagram.hpp``
* Leave the class name out of diagrams for methods of any abstract class, not only of one named ``Ports``
* Run hooks and restart timeouts on a self-transition
* Let the transition table decide about a goal that arrives while another is active. ``ActionServer`` aborts the active goal if it takes the new one, and rejected every new goal before.
* Contributors: Sander van Dijk

0.2.0 (2026-12-25)
------------------
* Let ``enable_inspection`` take a name, for nodes with several machines
* Describe machines in Mermaid by default
* Contributors: Sander van Dijk

0.1.0 (2026-12-25)
------------------
* Run Boost.SML state machines in nodes and lifecycle nodes, with pausing and resetting
* Turn subscriptions, services, timers and offered actions into events
* Call services and actions from the transition table, with every outcome as an event
* Call the methods of ports and other dependencies straight from the table
* Run code while in a state, when entering or leaving it, or after a timeout
* Publish the active states and the diagram, and log transitions
* Add helpers to test transition tables and nodes
* Contributors: Sander van Dijk
