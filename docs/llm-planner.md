# LLM motion planner

## Launch LLM Planner (Ollama)
Install and start Ollama, then pull a model:
```bash
ollama pull llama3.2   # or mistral, etc.
```

Launch the planner node (the default model in the launch file is still `llama2`, so pass `model:=` to use another; Ollama is expected on `http://localhost:11434`):
```bash
ros2 launch ur_llm_planner llm_planner.launch.py

# Different model
ros2 launch ur_llm_planner llm_planner.launch.py model:=mistral

# Anthropic Claude fallback
ros2 launch ur_llm_planner llm_planner.launch.py backend:=anthropic model:=claude-haiku-4-5-20251001
```

Send a natural language command directly:
```bash
ros2 service call /ur/execute_command ur_interfaces/srv/ExecuteCommand \
  '{command: "pick the red box from the AMR and place it on the shelf"}'
```

Or trigger via the handoff coordinator (the planner subscribes to `/vla_instruction` automatically):
```bash
ros2 topic pub --once /vla_instruction std_msgs/msg/String \
  '{data: "pick the box_A from the AMR and place it on the shelf"}'
```

## Evaluate planner accuracy
Run the offline accuracy evaluator against a live Ollama instance (no ROS 2 needed):
```bash
python3 tests/eval_planner_accuracy.py

# Different model or URL
python3 tests/eval_planner_accuracy.py --model mistral
python3 tests/eval_planner_accuracy.py --url http://192.168.1.10:11434 --model llama3.2

# Show full plan output for every test case
python3 tests/eval_planner_accuracy.py --verbose
```

Checks each plan for: valid JSON, known actions only, correct gripper ordering (open before close), starts with a named pose, ends at home, and valid Cartesian field types.
Exit code 0 if ≥ 60% of checks pass, 1 otherwise — suitable for CI.
