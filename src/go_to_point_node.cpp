#include "oxebots_strategy/go_to_point_node.h"
#include <cmath>

namespace {
// (Opcional) Função para normalizar ângulo, caso precise no futuro
double normalizeAngle(double angle)
{
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}
} // namespace

namespace oxebots_strategy
{ 

GoToPointNode::GoToPointNode(const std::string& name, const BT::NodeConfig& config, rclcpp::Node::SharedPtr node)
  : BT::StatefulActionNode(name, config), node_(node)
{
  auto goal_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local();
  goal_pub_ = node_->create_publisher<oxebots_interfaces::msg::RobotGoal>("/robot_goal", goal_qos);
  
  game_data_sub_ = node_->create_subscription<oxebots_interfaces::msg::GameData>(
    "/game_data", 10, std::bind(&GoToPointNode::gameDataCallback, this, std::placeholders::_1));
  
  RCLCPP_INFO(node_->get_logger(), "GoToPointNode (Zone Strategy 5.5x4m) configurado.");
}

BT::PortsList GoToPointNode::providedPorts()
{
  return { BT::InputPort<unsigned int>("robot_id") };
}

void GoToPointNode::gameDataCallback(const oxebots_interfaces::msg::GameData::SharedPtr msg)
{
  last_game_data_ = msg;
}

std::optional<oxebots_interfaces::msg::RobotGameData> GoToPointNode::getRobotData(unsigned int robot_id) {
    if (!last_game_data_) return std::nullopt;
    for (const auto& ally : last_game_data_->robots.allies) {
        if (ally.id == robot_id) return ally;
    }
    return std::nullopt;
}

BT::NodeStatus GoToPointNode::onStart()
{
  if (!getInput<unsigned int>("robot_id", robot_id_)) {
      RCLCPP_ERROR(node_->get_logger(), "Missing required input [robot_id]");
      return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::RUNNING;
}

// ---------------------------------------------------------
// LÓGICA DE ZONAS APLICADA AQUI (CAMPO 5.5m x 4m)
// ---------------------------------------------------------
BT::NodeStatus GoToPointNode::onRunning()
{
  // 1. Verificar se temos dados
  if (!last_game_data_) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "GoToZone: Esperando dados do jogo...");
    return BT::NodeStatus::RUNNING;
  }

  auto robot_data = getRobotData(robot_id_);
  if (!robot_data) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "GoToZone: Esperando dados do robô %d...", robot_id_);
      return BT::NodeStatus::RUNNING;
  }

  // 2. Definir as coordenadas da bola
  double ball_x = last_game_data_->ball.x;
  double ball_y = last_game_data_->ball.y;

  // 3. Lógica de Decisão por Zona
  bool chase_ball = false;    // Devo perseguir a bola?
  double home_x = 0.0;        // Posição de espera X
  double home_y = 0.0;        // Posição de espera Y

  // --- CONFIGURAÇÃO DO CAMPO (MILÍMETROS) ---
  // Comprimento: 5500mm -> X vai de -2750 a +2750
  // Largura: 4000mm -> Y vai de -2000 a +2000
  
  if (robot_id_ == 0) { 
      // --- GOLEIRO ---
      // Área de atuação: X < -2000 (Últimos 75cm do campo)
      if (ball_x < -2000.0) {
          chase_ball = true;
      } else {
          // Home: Centro do gol, levemente adiantado
          // Gol fica em -2750. Posicionamos em -2600.
          home_x = -2600.0; 
          home_y = 0.0;
          
          // Opcional: Goleiro segue a bola lateralmente (Y) dentro dos limites do gol
          if (ball_y > 300.0) home_y = 300.0;
          else if (ball_y < -300.0) home_y = -300.0;
          else home_y = ball_y;
      }
  } 
  else if (robot_id_ == 1) { 
      // --- DEFENSOR / MEIO-CAMPO ---
      // Área de atuação: Entre a área do goleiro e um pouco depois do meio (-2000 a +500)
      if (ball_x >= -2000.0 && ball_x < 500.0) {
          chase_ball = true;
      } else {
          // Home: Posição defensiva intermediária
          home_x = -1375.0; // Metade do campo defensivo
          home_y = ball_y / 2.0; // Segue um pouco a bola lateralmente para fechar ângulos
      }
  } 
  else if (robot_id_ == 2) { 
      // --- ATACANTE ---
      // Área de atuação: Do meio campo para frente (X > -500)
      // Damos uma sobreposição de 1 metro com o zagueiro para não ter "zona morta"
      if (ball_x >= -100.0) {
          chase_ball = true;
      } else {
          // Home: Espera avançado no ataque, pronto para receber passe
          home_x = 500.0;
          home_y = ball_y; 
      }
  }
  else {
      // Robô desconhecido fica parado onde está
      home_x = robot_data->x;
      home_y = robot_data->y;
  }

  // 4. Definir o alvo final baseado na decisão acima
  if (chase_ball) {
      target_pos_.x = ball_x;
      target_pos_.y = ball_y;
  } else {
      target_pos_.x = home_x;
      target_pos_.y = home_y;
  }

  // 5. Verificar se chegou (Só retornamos SUCCESS se o objetivo era a bola e chegamos nela)
  double dist_to_goal = std::hypot(robot_data->x - target_pos_.x, robot_data->y - target_pos_.y);
  // if (chase_ball && dist_to_goal < 150.0) {
  //     RCLCPP_INFO(node_->get_logger(), "Robô %d capturou a bola!", robot_id_);
  //     return BT::NodeStatus::SUCCESS;
  // }

  // 6. Calcular Orientação (Sempre olhando para o gol adversário)
  double opponent_goal_x, opponent_goal_y;
  auto blackboard = config().blackboard;
  if (!blackboard->get("opponent_goal_x", opponent_goal_x) || !blackboard->get("opponent_goal_y", opponent_goal_y)) {
      // Fallback: Gol oponente fica no X positivo máximo (Metade de 5500)
      opponent_goal_x = 2750.0; 
      opponent_goal_y = 0.0;
  }
  
  target_w_ = std::atan2(opponent_goal_y - robot_data->y, opponent_goal_x - robot_data->x);
  
  // 7. Publicar Comando
  auto goal_msg = std::make_unique<oxebots_interfaces::msg::RobotGoal>();
  goal_msg->robot_id = robot_id_; 
  goal_msg->pose.header.stamp = node_->now();
  goal_msg->pose.header.frame_id = "odom"; 
  goal_msg->pose.pose.position.x = target_pos_.x;
  goal_msg->pose.pose.position.y = target_pos_.y;
  
  goal_msg->pose.pose.orientation.z = std::sin(target_w_ * 0.5);
  goal_msg->pose.pose.orientation.w = std::cos(target_w_ * 0.5);

  goal_pub_->publish(std::move(goal_msg));

  return BT::NodeStatus::RUNNING;
}

void GoToPointNode::onHalted()
{
  if (auto robot_data = getRobotData(robot_id_)) {
    // Código de parada (mantido igual)
    auto goal_msg = std::make_unique<oxebots_interfaces::msg::RobotGoal>();
    goal_msg->robot_id = robot_id_;
    goal_msg->pose.pose.position.x = robot_data->x;
    goal_msg->pose.pose.position.y = robot_data->y;
    goal_msg->pose.pose.orientation.w = 1.0; 
    goal_pub_->publish(std::move(goal_msg));
  }
}

}  // namespace oxebots_strategy