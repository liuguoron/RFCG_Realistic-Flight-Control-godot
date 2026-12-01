extends AssemblyFixtureModule
class_name AssemblyFailingModule

## A module whose initialisation always fails. Used by the rollback tests: the
## assembly must clean up the nodes it created instead of leaving a half-built
## vehicle behind.


func _init() -> void:
	init_ok = false
	tag = "failing"
