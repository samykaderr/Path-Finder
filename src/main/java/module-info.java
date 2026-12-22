module com.miniprojet.robot {
    requires javafx.controls;
    requires javafx.fxml;

    exports com.miniprojet.robot;
    exports com.miniprojet.robot.model;
    exports com.miniprojet.robot.algorithm;
    exports com.miniprojet.robot.view;

    opens com.miniprojet.robot to javafx.fxml;
}
