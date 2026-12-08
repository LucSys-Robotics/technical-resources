#!/usr/bin/env python3
import os
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from ollama_ros_msgs.srv import Chat   # Use the actual package/message type.
import json
import time
from typing import List, Dict, Optional

import openai   # Added here.

class OllamaChatNode(Node):
    def __init__(self):
        super().__init__('ollama_server')

        # Create the service.
        self.chat_service = self.create_service(
            Chat, 'chat_service', self.handle_chat_request)

        # ------------------------------------------
        # Declare parameters with defaults.
        self.declare_parameter('base_url',   'http://localhost:11434/v1')
        self.declare_parameter('api_key',    'ollama')
        self.declare_parameter('use_model',  '')          # An empty string requests automatic selection.
        self.declare_parameter('stream',     False)
        self.declare_parameter('temperature',0.5)
        self.declare_parameter('history_length', 10)

        # Read parameters.
        self.base_url   = self.get_parameter('base_url').value
        self.api_key    = os.environ.get('LUCSYS_OLLAMA_API_KEY', self.get_parameter('api_key').value)
        self.stream     = self.get_parameter('stream').value
        self.temperature= self.get_parameter('temperature').value
        self.history_length = self.get_parameter('history_length').value
        self.use_model  = self.get_parameter('use_model').value

        # Create the OpenAI-compatible client using parameters.
        self.client = openai.OpenAI(base_url=self.base_url, api_key=self.api_key)

        # Select the explicit model parameter first; otherwise choose automatically.
        self.initialize_models()   # Fetch available models.
        self.use_model = self.get_parameter('use_model').value
        if not self.use_model:
            self.select_model()        # Automatically select the first model.
        else:
            self.get_logger().info(f'Using forced model: {self.use_model}')
        # Initialize conversation history.
        self.conversation_history = [
            {"role": "system", "content": "You are a helpful assistant"}]
        self.get_logger().info('Ollama(OpenAI-compat) Chat Server initialized')

    # Fetch the model list.
    def initialize_models(self):
        try:
            models = self.client.models.list()
            self.available_models = [m.id for m in models.data]
            self.get_logger().info(f"Available models: {', '.join(self.available_models)}")
        except Exception as e:
            self.get_logger().error(f"Error getting models: {e}")
            self.available_models = []

    def select_model(self):
        if self.use_model:
            return  # Already specified through a parameter.
        if not self.available_models:
            self.get_logger().error("No models available")
            return
        self.use_model = self.available_models[0]
        self.get_logger().info(f"Auto-selected model: {self.use_model}")

    # Service callback.
    def handle_chat_request(self, request, response):
        try:
            user_message = request.content
            self.conversation_history.append({"role": "user", "content": user_message})
            self.get_logger().info(f"Received: {user_message}")

            ts = time.time()
            reply = self.get_response(self.conversation_history)
            self.get_logger().info(f"Response ({time.time()-ts:.2f}s): {reply}")

            if reply:
                self.conversation_history.append({"role": "assistant", "content": reply})
                self.conversation_history = self.process_data(self.conversation_history)

                response.content = reply
                response.model   = self.use_model
                response.is_done = True
            else:
                response.content = "Error processing request"
                response.model   = self.use_model
                response.is_done = False
        except Exception as e:
            self.get_logger().error(f"Error processing request: {e}")
            response.content = "Error processing request"
            response.model   = self.use_model or ""
            response.is_done = False
        return response

    # Call the language model.
    def get_response(self, messages: List[Dict[str, str]]) -> Optional[str]:
        try:
            if not self.stream:
                # Non-streaming mode.
                resp = self.client.chat.completions.create(
                    model=self.use_model,
                    messages=messages,
                    temperature=self.temperature,
                    stream=False
                )
                return resp.choices[0].message.content

            # Streaming mode, if requested.
            full = ""
            for chunk in self.client.chat.completions.create(
                    model=self.use_model,
                    messages=messages,
                    temperature=self.temperature,
                    stream=True
                    ):
                delta = chunk.choices[0].delta.content or ""
                full += delta
            return full

        except Exception as e:
            self.get_logger().error(f"OpenAI API error: {e}")
            return None

    # Other utility functions.
    def process_data(self, data_list: List[Dict[str, str]]) -> List[Dict[str, str]]:
        return data_list[-self.history_length:]


def main(args=None):
    rclpy.init(args=args)
    node = OllamaChatNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
