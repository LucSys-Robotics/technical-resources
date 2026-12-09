import os
import yaml
import json
import sys
import rclpy
from rclpy.node import Node
from interfaces.action import Progress
from std_msgs.msg import String
from largemodel.utils import large_model_interface
from largemodel.utils.large_model_interface import ModelInitError
from rclpy.action import ActionClient
from ament_index_python.packages import get_package_share_directory
from largemodel.utils.promot import get_prompt

import time
import re
import functools


def measure_execution_time(func):
    'Decorator that measures function execution time and reports it through ROS logging.'
    @functools.wraps(func)
    def wrapper(self, *args, **kwargs):
        # Record start time.
        start_time = time.time()
        # Call the original function.
        result = func(self, *args, **kwargs)
        # Record end time.
        end_time = time.time()
        # Calculate execution time.
        execution_time = end_time - start_time
        # Record execution time through ROS logging.
        if hasattr(self, 'get_logger'):
            self.get_logger().info(f"[性能统计] {func.__name__} 函数执行时间: {execution_time:.4f} 秒")
        else:
            # Print execution time if ROS logging is unavailable.
            print(f"[性能统计] {func.__name__} 函数执行时间: {execution_time:.4f} 秒")
        return result
    return wrapper

class LargeModelService(Node):
    def __init__(self):
        super().__init__("LargeModelService")

        self.init_param_config()  # Initialize parameter configuration.
        self.init_largemodel()  # Initialize the language model.
        self.init_ros_comunication()  # Initialize ROS communication.

        self.get_logger().info(
            "LargeModelService node Initialization completed..."
        )  # Print log messages.
        msg = String(data=f"初始化完成，可直接执行功能")
        self.text_pub.publish(msg)

    def init_largemodel(self):
        try:
            # Create the model-interface client.
            self.model_client = large_model_interface.model_interface()
        except ModelInitError as e:
            self.fatal(str(e))
        self.model_client.init_Multimodel()  # Initialize the execution-layer model; the decision-layer model needs no initialization here.
        self.model_client.init_Map_mapping(
            self.get_map_mapping()
        )
        self.new_order_cycle = True  # New instruction-cycle flag.

    def init_param_config(self):
        self.pkg_path = get_package_share_directory("largemodel")
        self.image_save_path = os.path.join(
            self.pkg_path, "resources_file", "image.png"
        )
        # Declare parameters.
        self.declare_parameter("text_chat_mode", False)
        self.declare_parameter("is_dual_model", False)
        # Read parameter-server values.
        self.text_chat_mode = (
            self.get_parameter("text_chat_mode").get_parameter_value().bool_value
        )
        self.isdual_model = (
            self.get_parameter("is_dual_model").get_parameter_value().bool_value
        )
        # Set the grasping launch-file path.
        self.map_mapping_config = os.path.join(self.pkg_path, "config", "map_mapping.yaml")
        self.seewhat_func = False


    def init_ros_comunication(self):
        # Subscribe to action-execution state.
        self.actionstatus_sub = self.create_subscription(
            String, "actionstatus", self.actionstatus_callback, 1
        )
        # Create an action client connecting to action_service.
        self._action_client = ActionClient(self, Progress, "action_service")
        # Subscribe to the ASR topic.
        self.asrsub = self.create_subscription(String, "voice_words", self.asr_callback, 1)
        # Subscribe to seewhat.
        self.seewhat_sub = self.create_subscription(
            String, "seewhat_handle", self.seewhat_callback, 1
        )
        # Create the text-interaction publisher.
        self.text_pub = self.create_publisher(String, "feedback_words", 1)


    def asr_callback(self, msg):
        self.action_agent(type="text", prompt=msg.data)

    def actionstatus_callback(self, msg):
        if (
            msg.data == "finish"
        ):  # Receiving finish ends the current instruction and permits a new instruction cycle.
            self.new_order_cycle = True
            self.get_logger().info(
                f"The current instruction cycle has ended"
            )  # The current instruction cycle has ended.
        # if (
        #     msg.data == "get_current_pose_success"
        # ):
        else:  # Feed action results back to the execution-layer model.
            self.get_logger().info(
                f"action_status:{msg.data}"
            )


    def seewhat_callback(self, msg):
        self.get_logger().info(
                f"seewhat_use_vision_largemodel"
            )
        if msg.data == "seewhat":
            self.action_agent(type="image",prompt="")
        else:
            self.seewhat_func = True
            self.action_agent(type="image",prompt=(f"继续执行{msg.data}"))

    def action_agent(self, type, prompt):
        # if self.new_order_cycle:
        # system_prompt = get_prompt(): obtain the prompt before printing (inactive example).
        # Print the system prompt to a file or terminal (inactive example).
        #     self.get_logger().info("========== SYSTEM PROMPT START ==========")
        # Long prompts may require segmented or direct printing (inactive example).
        # print(system_prompt): direct terminal output avoids ROS-log truncation (inactive example).
        #     self.get_logger().info("========== SYSTEM PROMPT END ==========")

        #     self.model_client.init_Multimodel_history(system_prompt)
        #     self.new_order_cycle = False
        if self.new_order_cycle:  # Check whether this is a new task cycle.
            # If the previous instruction finished, clear conversation history and start a new context.
            self.model_client.init_Multimodel_history(
                get_prompt()
            )  # Initialize execution-layer conversation history.
            self.new_order_cycle = False

        if type == "text":
            self.model_client.init_Map_mapping(
                self.get_map_mapping()
            )
            if self.isdual_model :
                execute_instructions = self.model_client.TaskDecision(
                    prompt
                )
                if not execute_instructions[0]:
                    self.get_logger().error(
                        f"LargeScaleModel return: {execute_instructions[1]} ,The format was unexpected. "
                    )

        self.instruction_process(
            type=type, prompt=prompt
        )  # Ask the execution-layer model to generate and execute an action list.


    # @measure_execution_time
    def instruction_process(self, type, prompt):
        'Construct the inference request according to input type (text/image) and return the result.'
        # if type == "text":
        # Print the user's instruction (inactive example).
        #     self.get_logger().info(f"User prompt: {prompt}")
        #     print(f"User prompt: {prompt}")
        #     raw_content = self.model_client.multimodelinfer(prompt)
        if type == "text":
            raw_content = self.model_client.multimodelinfer(prompt)
            json_str = self.extract_json_content(raw_content)
            if json_str is not None:
                # Parse JSON and separate action and response fields.
                action_plan_json = json.loads(json_str)
                action_list = action_plan_json.get("action", [])
                llm_response = action_plan_json.get("response", "")
            else:
                self.get_logger().info(
                    f"LargeScaleModel return: {json_str},The format was unexpected. The output format of the AI model at the execution layer did not meet the requirements"
                )
                return
            if self.text_chat_mode:
                msg = String(data=f'{llm_response}')
                self.text_pub.publish(msg)
            self.get_logger().info(
                f'"action": {action_list}, "response": {llm_response}'
            )
            self.send_action_service(
                action_list, llm_response
            )  # Send the action list and response asynchronously to ActionServer.

        elif type == "image":
            if self.seewhat_func :
                prompt_seewhat = "识别图片中的所有物体,并以JSON格式输出其bbox的坐标及其中文名称"
                bbox_json = self.model_client.multimodelinfer(
                    prompt_seewhat, image_path=self.image_save_path, seewhat_func=True
                )
                self.get_logger().info(f'{bbox_json}')
                raw_content = self.model_client.multimodelinfer(
                    prompt+bbox_json, image_path=self.image_save_path
                )

            else:
                prompt_seewhat = "机器人反馈:执行seewhat()完成"
                raw_content = self.model_client.multimodelinfer(
                    prompt_seewhat+prompt, image_path=self.image_save_path
                )
            json_str = self.extract_json_content(raw_content)
            if json_str is not None:
                # Parse JSON and separate action and response fields.
                action_plan_json = json.loads(json_str)
                action_list = action_plan_json.get("action", [])
                llm_response = action_plan_json.get("response", "")
            else:
                self.get_logger().info(
                    f"LargeScaleModel return: {json_str},The format was unexpected. The output format of the AI model at the execution layer did not meet the requirements"
                )
                return
            if self.text_chat_mode and not self.seewhat_func:
                msg = String(data=f'{llm_response}')
                self.text_pub.publish(msg)
            self.get_logger().info(
                f'"response": {llm_response}'
            )
            self.send_action_service(
                action_list, llm_response
            )  # Send the action list and response asynchronously to ActionServer.
            self.seewhat_func = False

    def send_action_service(self, actions, text):
        goal_msg = Progress.Goal()  # Create the goal message.
        goal_msg.actions = actions  # Set the action list in the goal.
        goal_msg.llm_response = text
        self._send_goal_future = self._action_client.send_goal_async(goal_msg,feedback_callback=self.feedback_callback)
        # Register the response callback for the sent goal.
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()  # Get the goal handle.
        if not goal_handle.accepted:
            self.get_logger().info(
                "action_client message: action service rejected action list"
            )  # The goal was rejected.
            return
    #     self.get_logger().info(
    #         "action_client message: action service accepted action list"
    #     )
    #     self._get_result_future = goal_handle.get_result_async()
    #     self._get_result_future.add_done_callback(self.get_result_callback)

    # def get_result_callback(self, future):
    #     result = future.result().result


    def feedback_callback(self, feedback_msg):
        self.get_logger().info(
            "Received feedback: {}".format(feedback_msg.feedback.status)
        )

    @staticmethod
    def extract_json_content(
        raw_content,
    ):  # Parse variables and extract JSON.
        try:
            # Method 1: split the code block.
            if "```json" in raw_content:
                # Split the code block and take its middle section.
                json_str = raw_content.split("```json")[1].split("```")[0].strip()
            elif "```" in raw_content:
                # Handle a code block without a language label.
                json_str = raw_content.split("```")[1].strip()
            else:
                # Try direct parsing.
                json_str = raw_content

            # Method 2: extract with a regular expression as fallback.
            if not json_str:

                match = re.search(r"\{.*\}", raw_content, re.DOTALL)
                if match:
                    json_str = match.group()
            return json_str
        except Exception as e:
            return None

    def fatal(self, msg: str):
        self.get_logger().fatal(msg)
        rclpy.shutdown()   # Stop the executor.
        sys.exit(1)        # Signal abnormal termination to launch.

    def get_map_mapping(self):
        'Obtain the map mapping.'
        with open(self.map_mapping_config, 'r', encoding='utf-8') as file:
            yaml_data = yaml.safe_load(file)
        map_mapping = "#地图映射\n\n"
        # Iterate through YAML to extract symbols and names.
        for symbol, area_info in yaml_data.items():
            name = area_info['name']
            map_mapping += f"'{symbol}': '{name}',\n"
        return map_mapping


def main(args=None):
    rclpy.init(args=args)
    model_service = LargeModelService()
    rclpy.spin(model_service)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
