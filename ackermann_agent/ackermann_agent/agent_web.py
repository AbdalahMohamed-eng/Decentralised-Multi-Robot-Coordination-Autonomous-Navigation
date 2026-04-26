#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from tf2_ros import Buffer, TransformListener
from sensor_msgs.msg import CompressedImage
from ackermann_msgs.srv import DetectObject
from google import genai
import json
import os
import re
import threading
import requests
import base64
import action_msgs.msg
from std_msgs.msg import String, Empty
from std_srvs.srv import Empty as EmptySrv


class WebAgentNode(Node):
    def __init__(self):
        super().__init__('web_agent_node')

        # Callback for web interface
        self.reply_callback = None      
        self.status_callback = None     

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.current_pose = None
        self.latest_image = None
        self.pose_sub = self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, 10)
        self.image_sub = self.create_subscription(CompressedImage, '/camera/image/compressed', self.image_callback, 1)
        self.voice_sub = self.create_subscription(String, '/voice_commands', self.voice_callback, 10)

        self.llm_lock = threading.Lock()

        self.dino_client = self.create_client(DetectObject, 'detect_object')

        self.camera_trigger_pub = self.create_publisher(Empty, '/camera/trigger', 10)
        self.pending_vision_object = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.declare_parameter('locations_file', '')

        self.memory = {}
        self.current_goal_handle = None
        self.task_summary_memory = ""
        
        self.declare_parameter('use_local_model', False)
        self.use_local_model = self.get_parameter('use_local_model').get_parameter_value().bool_value
        
        self.declare_parameter('local_model_name', 'gemma4:e2b')
        self.local_model_name = self.get_parameter('local_model_name').get_parameter_value().string_value

        self.config_dir = os.path.join(os.path.expanduser('~'), 'ackermann_ws', 'src', 'ackermann_agent', 'locations')
        locations_file_param = self.get_parameter('locations_file').get_parameter_value().string_value
        if locations_file_param:
            self._load_locations(locations_file_param)

        if self.use_local_model:
            self.get_logger().info(f"Using local model: {self.local_model_name} (via Ollama)")
            self.client = "local" 
            self.chat = None
            self.ollama_history = []
            self.get_logger().info("LLM Initialized. Preparing Initial Prompt...")
            self._initialize_llm()
        else:
            self.api_key = os.environ.get("LLM_API_KEY") or os.environ.get("GEMINI_API_KEY")
            if not self.api_key:
                self.get_logger().error("LLM_API_KEY or GEMINI_API_KEY environment variable not set.")
                self.client = None
            else:
                self.client = genai.Client(api_key=self.api_key)
                self.chat = self.client.chats.create(model='gemma-3-27b-it')
                self.get_logger().info("LLM Initialized. Preparing Initial Prompt...")
                self._initialize_llm()

        self.get_logger().info("Web Agent Node Ready.")

    # Emit helpers 

    def _emit_reply(self, text):
        self.get_logger().info(f"Agent Reply: {text}")
        if self.reply_callback:
            self.reply_callback(text)

    def _emit_status(self, text):
        self.get_logger().info(f"Agent Status: {text}")
        if self.status_callback:
            self.status_callback(text)

    # LLM Initialization & Processing

    def _initialize_llm(self):
        if not self.client:
            return

        vision_tool = ""
        vision_example = ""
        if self.use_local_model or self.dino_client.service_is_ready():
            vision_tool = "\n        6. find_object(object_name: str) - Call to find one or more objects in the camera. To check an object's state, provide multiple options separated by periods (e.g., \"open door. closed door.\")."
            vision_example = """

        User: "Is the door in front of you open or closed?"
        {
          "thought": "I need to check the state of the door. I will ask the vision tool to look for both states simultaneously.",
          "tool": "find_object",
          "args": {"object_name": "open door. closed door."}
        }"""

        system_prompt = """
        You are an autonomous robot agent. You can understand user requests, reason about your environment, and use specific tools.
        Your tools are:
        1. save_current_location(location_name: str) - Call to remember the current location in memory.
        2. navigate_to_location(location_name: str) - Call to drive to a known location previously saved in memory.
        3. list_mapped_objects() - List the locations currently stored in memory.
        4. save_locations_to_file(filename: str) - Call to save the currently mapped locations to a named JSON file.
        5. load_locations_from_file(filename: str) - Call to load a previously saved JSON file of mapped locations into memory.""" + vision_tool + """
        
        CRITICAL RULES FOR NAVIGATION:
        When calling navigate_to_location, you MUST use the EXACT string from the CURRENT MAPPED LOCATIONS list. 
        If the user asks for a synonym (e.g. they say "toilet" but the list has "bathroom"), use your intelligence to deduce the intent, and output the EXACT mapped name ("bathroom").
        
        Always return JSON format!
        
        EXAMPLES:
        User: "Remember this spot as the kitchen."
        {
          "thought": "I need to save the current location with the name 'kitchen'.",
          "tool": "save_current_location",
          "args": {"location_name": "kitchen"}
        }

        User: "Go to the restroom." (assuming "bathroom" is in CURRENT MAPPED LOCATIONS)
        {
          "thought": "The user wants to go to the restroom. In my known locations list, I have 'bathroom', which is a synonym.",
          "tool": "navigate_to_location",
          "args": {"location_name": "bathroom"}
        }
        
        User: "Load my house layout file."
        {
          "thought": "I need to load the locations from the file 'house_layout'.",
          "tool": "load_locations_from_file",
          "args": {"filename": "house_layout"}
        }

        User: "Go to the place where we eat."
        {
          "thought": "I need to navigate to the dining room.",
          "tool": "navigate_to_location",
          "args": {"location_name": "dining room"}
        }""" + vision_example + """

        CRITICAL RULES:
        - SEQUENTIAL EXECUTION: Execute multi-step tasks ONE tool call at a time. Output EXACTLY ONE JSON block per turn. Wait for the 'System Message' result before issuing the next tool call.
        - ENVIRONMENT: You drive a physical robot in the real world. Movement takes time and space constraints physically exist.
        - ERROR HANDLING: If a tool fails or navigation aborts, inform the user immediately instead of pretending it succeeded.
        - LAZINESS GUARDRAIL: NEVER claim you see or do not see an object without FIRST using the find_object tool.
        - LAZINESS GUARDRAIL: NEVER claim a location doesn't exist without checking the CURRENT MAPPED LOCATIONS.
        - DO NOT simulate actions or estimate coordinates; rely entirely on CURRENT ROBOT POSE.
        - EMPTY LOCATIONS: If the user asks to navigate but CURRENT MAPPED LOCATIONS is empty, DO NOT use navigate_to_location. Instead, reply asking the user what environment or location they are currently in.
        - AUTO-LOAD LOCATIONS: If the user states the current environment or building (e.g., "We are in reception", "We are at home"), use the load_locations_from_file tool to load that environment's locations file (e.g., filename: "reception", "home").
        
        Or reply directly to user (no tool needed):
        User: "Hello"
        {
           "thought": "The user is greeting me.",
           "reply": "Hello! Where would you like to go today?"
        }
        """

        if self.use_local_model:
            self.ollama_history.append({"role": "system", "content": system_prompt})
        else:
            self.chat.send_message(system_prompt)

    def process_user_input(self, text):
        # We use a lock to ensure thread safety if typing and voice happen simultaneously
        with self.llm_lock:
            self._process_user_input_locked(text)

    def _process_user_input_locked(self, text):
        self.get_logger().info(f"User Request: {text}")
        if not self.client:
            self._emit_reply("Error: LLM not initialized. Check your configuration.")
            return

        try:
            known_locations = list(self.memory.keys())
            current_pose = self.get_current_pose()
            if current_pose:
                pose_str = f"X: {current_pose.position.x:.2f}, Y: {current_pose.position.y:.2f}"
            else:
                pose_str = "Unknown"
            context_text = f"COMPLETED TASKS SUMMARY:\n{self.task_summary_memory}\n\nCURRENT MAPPED LOCATIONS: {known_locations}\nCURRENT ROBOT POSE: {pose_str}\n\nUSER REQUEST: {text}"

            # Prevent chat history from growing indefinitely to save tokens
            if self.use_local_model:
                if len(self.ollama_history) > 10:
                    self.ollama_history = [self.ollama_history[0]] + self.ollama_history[-8:]
            elif hasattr(self.chat, '_curated_history'):
                history = self.chat._curated_history

                task_start_indices = []
                for i, msg in enumerate(history):
                    if i < 2: continue
                    if getattr(msg, 'role', '') == 'user':
                        try:
                            content = msg.parts[0].text
                            if "USER REQUEST: System Message:" not in content:
                                task_start_indices.append(i)
                        except AttributeError:
                            pass

                if len(task_start_indices) > 2:
                    cutoff_idx = task_start_indices[-2]

                    try:
                        old_task_text = ""
                        for msg in history[2:cutoff_idx]:
                            role = getattr(msg, 'role', 'unknown')
                            txt = msg.parts[0].text if hasattr(msg, 'parts') and msg.parts else ""
                            old_task_text += f"[{role}]: {txt}\n"

                        summary_prompt = (
                            "Summarize the following completed robot task in 1-2 concise bullet points. "
                            "Focus on what was requested and what was achieved. Do not include JSON.\n\n"
                            f"{old_task_text}"
                        )
                        summarizer_chat = self.client.chats.create(model='gemma-3-27b-it')
                        summary_response = summarizer_chat.send_message(summary_prompt)
                        self.task_summary_memory += f"{summary_response.text.strip()}\n"
                        self.get_logger().info(f"Summarized old task: {self.task_summary_memory.strip()}")

                    except Exception as e:
                        self.get_logger().error(f"Failed to summarize old tasks: {e}")

                    pruned_history = history[:2] + history[cutoff_idx:]
                    self.chat._curated_history = pruned_history
                    if hasattr(self.chat, '_comprehensive_history'):
                        self.chat._comprehensive_history = pruned_history

            if self.use_local_model:
                self.ollama_history.append({"role": "user", "content": context_text})
                
                payload = {
                    "model": self.local_model_name,
                    "messages": self.ollama_history,
                    "stream": False
                }
                
                try:
                    resp = requests.post("http://localhost:11434/api/chat", json=payload)
                    resp.raise_for_status()
                    resp_json = resp.json()
                    clean_text = resp_json.get("message", {}).get("content", "").strip()
                    self.ollama_history.append({"role": "assistant", "content": clean_text})
                except Exception as e:
                    self.get_logger().error(f"Ollama request failed: {e}")
                    self._emit_reply("Error: Failed to connect to local Ollama instance.")
                    return
            else:
                response = self.chat.send_message(context_text)
                clean_text = response.text.strip()

            # JSON extraction
            fenced = re.search(r'```(?:json)?\s*(\{.*?\})\s*```', clean_text, re.DOTALL)
            if fenced:
                clean_text = fenced.group(1).strip()
            else:
                start_idx = clean_text.find("{")
                end_idx = clean_text.rfind("}")
                if start_idx != -1 and end_idx != -1:
                    clean_text = clean_text[start_idx:end_idx+1]

            def _fix_escapes(s):
                VALID = set('"\\/bfnrtu')
                result = []
                i = 0
                while i < len(s):
                    if s[i] == '\\' and i + 1 < len(s):
                        next_ch = s[i + 1]
                        if next_ch in VALID:
                            result.append(s[i])
                        else:
                            result.append('\\\\')
                        result.append(next_ch)
                        i += 2
                    else:
                        result.append(s[i])
                        i += 1
                return ''.join(result)

            clean_text = _fix_escapes(clean_text)
            data = json.loads(clean_text)
            self.get_logger().info(f"Agent Thought: {data.get('thought')}")

            if "reply" in data:
                self._emit_reply(data['reply'])
                return

            tool_name = data.get("tool")
            args = data.get("args", {})

            # Handling if 'args' is a direct string (LLM mistake)
            if isinstance(args, str):
                if tool_name == "find_object":
                    args = {"object_name": args}
                elif tool_name == "navigate_to_location":
                    args = {"location_name": args}
                elif tool_name == "save_current_location":
                    args = {"location_name": args}
                elif tool_name == "save_locations_to_file":
                    args = {"filename": args}
                elif tool_name == "load_locations_from_file":
                    args = {"filename": args}

            self._emit_status(f"🔧 Executing: {tool_name}")

            if tool_name == "save_current_location":
                self.save_current_location(args.get("location_name") if isinstance(args, dict) else args)
            elif tool_name == "navigate_to_location":
                self.navigate_to_location(args.get("location_name") if isinstance(args, dict) else args)
            elif tool_name == "list_mapped_objects":
                self.list_mapped_objects()
            elif tool_name == "save_locations_to_file":
                self.save_locations_to_file(args.get("filename") if isinstance(args, dict) else args)
            elif tool_name == "load_locations_from_file":
                self.load_locations_from_file(args.get("filename") if isinstance(args, dict) else args)
            elif tool_name == "find_object":
                self.find_object(args.get("object_name") if isinstance(args, dict) else args)
            else:
                self.get_logger().error(f"Unknown tool called by LLM: {tool_name}")
                self._process_user_input_locked(f"System Message: Unknown tool {tool_name}.")

        except Exception as e:
            self.get_logger().error(f"Error processing text or parsing JSON from LLM: {e}")
            self._emit_reply(f"Sorry, I encountered an error processing your request. Please try again.")

    # Tools (Exposed to LLM)

    def _load_locations(self, filename):
        if not filename.endswith('.json'):
            filename += '.json'
        filepath = os.path.join(self.config_dir, filename)
        if os.path.exists(filepath):
            try:
                with open(filepath, 'r') as f:
                    self.memory = json.load(f)
                self.get_logger().info(f"Loaded {len(self.memory)} locations from param {filepath}")
            except Exception as e:
                self.get_logger().error(f"Failed to load locations file from param: {e}")
        else:
            self.get_logger().warn(f"Param locations file not found: {filepath}")

    def load_locations_from_file(self, filename):
        if not filename.endswith('.json'):
            filename += '.json'
        filepath = os.path.join(self.config_dir, filename)

        if os.path.exists(filepath):
            try:
                with open(filepath, 'r') as f:
                    self.memory = json.load(f)
                self.get_logger().info(f"Loaded {len(self.memory)} locations from {filepath}")
                self._process_user_input_locked(f"System Message: Successfully loaded {filename}.")
            except Exception as e:
                self.get_logger().error(f"Failed to load locations file: {e}")
                self._process_user_input_locked(f"System Message: Failed to load {filename} because of an error: {e}")
        else:
            self.get_logger().error(f"Locations file not found: {filepath}")
            self._process_user_input_locked(f"System Message: File {filename} not found.")

    def save_locations_to_file(self, filename):
        if not filename.endswith('.json'):
            filename += '.json'

        if not os.path.exists(self.config_dir):
            os.makedirs(self.config_dir, exist_ok=True)

        filepath = os.path.join(self.config_dir, filename)
        try:
            with open(filepath, 'w') as f:
                json.dump(self.memory, f, indent=4)
            self.get_logger().info(f"Saved locations to {filepath}")
            self._process_user_input_locked(f"System Message: Successfully saved locations to {filename}.")
        except Exception as e:
            self.get_logger().error(f"Failed to save locations file: {e}")
            self._process_user_input_locked(f"System Message: Failed to save {filename} because of an error: {e}")

    def find_object(self, object_name):
        if not self.use_local_model:
            if not self.dino_client.wait_for_service(timeout_sec=1.0):
                self.get_logger().error("Grounding DINO service is not running.")
                self._process_user_input_locked("System Message: Vision failed. The Grounding DINO vision service is offline.")
                return

        self.get_logger().info(f"Triggering camera on-demand for '{object_name}'...")
        self.pending_vision_object = object_name
        self.camera_trigger_pub.publish(Empty())

        # The image_callback will pick up the pipeline when the hardware finishes.

    def save_current_location(self, location_name):
        current_pose = self.get_current_pose()
        if not current_pose:
            self.get_logger().warn("Cannot save location, map transform not available!")
            self._process_user_input_locked("System: Cannot get pose yet. Ensure localization is active.")
            return

        self.memory[location_name] = {
            "x": current_pose.position.x,
            "y": current_pose.position.y,
            "qz": current_pose.orientation.z,
            "qw": current_pose.orientation.w
        }
        self.get_logger().info(f"Memory Saved! '{location_name}' at X: {current_pose.position.x:.2f}, Y: {current_pose.position.y:.2f}")
        self._process_user_input_locked(f"System Message: Saved location {location_name} successfully.")

    def list_mapped_objects(self):
        objects = list(self.memory.keys())
        if not objects:
            msg = "My memory is currently empty. I haven't mapped anything yet."
        else:
            msg = f"I currently have these objects in memory: {', '.join(objects)}"

        self.get_logger().info(msg)
        self._process_user_input_locked(f"System Message: {msg}")

    def navigate_to_location(self, location_name):
        best_match = None
        for saved_name in self.memory.keys():
            if location_name.lower() == saved_name.lower():
                best_match = saved_name
                break

        if not best_match:
            self.get_logger().error(f"Location '{location_name}' not in memory!")
            self._process_user_input_locked(f"System Message: Location {location_name} unknown. I only know: {list(self.memory.keys())}")
            return

        location = self.memory[best_match]
        self.get_logger().info(f"Navigating to known location '{best_match}'...")
        self._emit_status(f"🚗 Navigating to '{best_match}'...")

        qx = 0.0
        qy = 0.0
        qz = location.get("qz", 0.0)
        qw = location.get("qw", 1.0)

        self.send_nav_goal(location["x"], location["y"], qx, qy, qz, qw)

    # ROS 2 Subscriptions & State

    def pose_callback(self, msg):
        self.current_pose = msg.pose.pose

    def image_callback(self, msg):
        self.get_logger().debug('Received compressed image frame.')

        if getattr(self, 'pending_vision_object', None) is not None:
            target_object = self.pending_vision_object
            self.pending_vision_object = None

            if self.use_local_model:
                self.get_logger().info("Frame acquired! Passing to local Ollama multimodal model...")
                
                def _ollama_vision_thread():
                    last_user_query = ""
                    for m in reversed(self.ollama_history):
                        if m.get("role") == "user" and not str(m.get("content", "")).startswith("System Message:"):
                            last_user_query = m["content"]
                            break
                    
                    prompt = f"The user just said: '{last_user_query}'. Based on the provided image, please answer their implied question concisely (max 2 sentences). If applicable, also report on the presence and location of the object: '{target_object}'."
                    b64_img = base64.b64encode(msg.data).decode('utf-8')
                    payload = {
                        "model": self.local_model_name,
                        "messages": [
                            {
                                "role": "user",
                                "content": prompt,
                                "images": [b64_img]
                            }
                        ],
                        "stream": False
                    }
                    try:
                        resp = requests.post("http://localhost:11434/api/chat", json=payload)
                        resp.raise_for_status()
                        resp_json = resp.json()
                        clean_text = resp_json.get("message", {}).get("content", "").strip()
                        
                        resp_msg = f"Vision Result: {clean_text}"
                        self.get_logger().info(f"Ollama Vision Result: {resp_msg}")
                        self.process_user_input(f"System Message: {resp_msg}")
                    except Exception as e:
                        self.get_logger().error(f"Ollama Vision call failed: {e}")
                        self.process_user_input("System Message: Vision service crashed while looking.")
                        
                threading.Thread(target=_ollama_vision_thread, daemon=True).start()

            else:
                self.get_logger().info("Frame acquired! Passing to Grounding DINO...")
                
                req_dino = DetectObject.Request()
                req_dino.image = msg
                req_dino.prompt = str(target_object)
    
                future_dino = self.dino_client.call_async(req_dino)
    
                def _dino_callback(f_d):
                    try:
                        resp_dino = f_d.result()
                        if not resp_dino.labels:
                            resp_msg = f"I looked, but I could not find a '{target_object}'."
                        else:
                            findings = []
                            for lbl, conf, cx in zip(resp_dino.labels, resp_dino.confidences, resp_dino.centers_x):
                                position = "straight ahead"
                                if cx < 0.35: position = "to my left"
                                elif cx > 0.65: position = "to my right"
                                findings.append(f"{lbl} ({position}, {conf*100:.0f}% confident)")

                            resp_msg = f"I found: {', '.join(findings)}."

                        self.get_logger().info(f"Vision Result: {resp_msg}")
                        self._process_user_input_locked(f"System Message: {resp_msg}")

                    except Exception as e:
                        self.get_logger().error(f"DINO call failed: {e}")
                        self._process_user_input_locked("System Message: Vision service crashed while looking.")
    
                future_dino.add_done_callback(_dino_callback)

        else:
            self.latest_image = msg

    def voice_callback(self, msg):
        self.get_logger().info(f"🎤 Received Voice Command: {msg.data}")
        self.process_user_input(msg.data)

    def get_current_pose(self):
        if self.current_pose:
            return self.current_pose

        try:
            now = rclpy.time.Time()
            trans = self.tf_buffer.lookup_transform('map', 'base_link', now)
            pose = Pose()
            pose.position.x = trans.transform.translation.x
            pose.position.y = trans.transform.translation.y
            pose.position.z = trans.transform.translation.z
            pose.orientation = trans.transform.rotation
            return pose
        except Exception as e:
            try:
                now = rclpy.time.Time()
                trans = self.tf_buffer.lookup_transform('map', 'base_footprint', now)
                pose = Pose()
                pose.position.x = trans.transform.translation.x
                pose.position.y = trans.transform.translation.y
                pose.position.z = trans.transform.translation.z
                pose.orientation = trans.transform.rotation
                return pose
            except Exception as e2:
                self.get_logger().warn(f"Could not get pose from AMCL or TF: {e2}")
                return None

    # Nav2 & Movement

    def send_nav_goal(self, x, y, qx=0.0, qy=0.0, qz=0.0, qw=1.0):
        self._execute_nav_goal(x, y, qx, qy, qz, qw)

    def _execute_nav_goal(self, x, y, qx, qy, qz, qw):
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.orientation.x = float(qx)
        goal_msg.pose.pose.orientation.y = float(qy)
        goal_msg.pose.pose.orientation.z = float(qz)
        goal_msg.pose.pose.orientation.w = float(qw)

        self.nav_client.wait_for_server()
        self.send_goal_future = self.nav_client.send_goal_async(goal_msg)
        self.send_goal_future.add_done_callback(self.nav_goal_response_callback)

    def cancel_current_nav_goal(self):
        if self.current_goal_handle:
            self.get_logger().info("Cancelling current navigation goal...")
            self.current_goal_handle.cancel_goal_async()
            self.current_goal_handle = None

    def nav_goal_response_callback(self, future):
        self.current_goal_handle = future.result()
        if not self.current_goal_handle.accepted:
            self.get_logger().info('Navigation rejected.')
            self._emit_status("❌ Navigation goal was rejected.")
            return

        self._get_result_future = self.current_goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.nav_result_callback)

    def nav_result_callback(self, future):
        status = future.result().status
        if status == action_msgs.msg.GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("Arrived at destination!")
            self._process_user_input_locked(f"System Message: Arrived at destination successfully.")
        else:
            self.get_logger().info(f"Navigation failed with status code: {status}")
            self._process_user_input_locked(f"System Message: Navigation failed (could not reach goal).")
