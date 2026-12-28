#include "core/json/estimation/private/parsing.hpp"
#include "simulation/actuators/public/data/helpers.hpp"
#include "simulation/estimation/public/components/ekf.hpp"
#include "simulation/estimation/public/components/lkf.hpp"

#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

class KalmanFilterTest : public testing::Test
{
  protected:
	estimation::LinearKalmanFilterParameters params;
	estimation::LinearKalmanFilterInput input{};

	void SetUp() override
	{
		params.P0.setIdentity();
		params.Q.setIdentity();
		params.R.setIdentity();
		params.R *= 2.0;
		input.Yt.p.data.setZero();
		input.Yt.v.data.setZero();
		input.Yt.w.data.setZero();
		input.Yt.q.data.setIdentity();
		input.operating_point.state.vx = 40.0;
		input.Yt.v.data.x() = 40.0;
		input.operating_point.input =
			actuators::pack_actuator_inputs_T<double>(actuators::ActuatorInputsVector_T<double>::Zero());
		input.u_actual_t_1 = input.operating_point.input;
	}
};

TEST_F(
	KalmanFilterTest,
	TrimHasZeroInnovation)
{
	estimation::LinearKalmanFilter filter(params);
	filter.step(input, 0.01);
	ASSERT_TRUE(filter.state.has_value());
	EXPECT_TRUE(filter.state->Pt.isApprox(params.P0));
	dynamics::RigidBodyState estimate = filter.step(input, 0.01);
	EXPECT_DOUBLE_EQ(estimate.v.data.x(), 40.0);
	EXPECT_TRUE(filter.state->zt.isZero());
	EXPECT_NEAR(filter.state->Pt(0, 0), 1.0, 1e-12);
}

TEST_F(
	KalmanFilterTest,
	PropagatesEachPreviousActuatorDeviationOnce)
{
	estimation::LinearKalmanFilter filter(params);
	actuators::ActuatorInputsVector_T<double> u = actuators::ActuatorInputsVector_T<double>::Zero();
	u(0) = 0.25;
	input.operating_point.input = actuators::pack_actuator_inputs_T<double>(u);
	input.lin_sol.B(0, 0) = 10.0;
	filter.step(input, 0.01);
	input.Yt.v.data.x() = 40.05;
	u(0) = 0.75;
	input.u_actual_t_1 = actuators::pack_actuator_inputs_T<double>(u);
	filter.step(input, 0.01);
	EXPECT_NEAR(filter.state->zt(0), 0.05, 1e-12);
	input.u_actual_t_1 = input.operating_point.input;
	filter.step(input, 0.01);
	EXPECT_NEAR(filter.state->zt(0), 0.05, 1e-12);
}

TEST_F(
	KalmanFilterTest,
	LinearAndExtendedCorrectionsAgreeForLinearPrediction)
{
	estimation::LinearKalmanFilter linear(params);
	estimation::ExtendedKalmanFilterParameters extended_params;
	extended_params.P0 = params.P0;
	extended_params.Q = params.Q;
	extended_params.R = params.R;
	estimation::ExtendedKalmanFilter extended(extended_params);
	linear.step(input, 0.01);
	linearization::DiscretizedLocalLinearization model;
	model.A.setIdentity();
	model.A(0, 1) = 0.1;
	model.B(0, 0) = 0.5;
	estimation::KalmanState pred = linear.predict(model, actuators::ActuatorInputsVector_T<double>::Ones());
	dynamics::StateVector_T<double> y = dynamics::StateVector_T<double>::Zero();
	y(0) = 1.5;
	estimation::KalmanState a = linear.correct(y, model.C, pred);
	estimation::KalmanState b = extended.correct(y, model.C, pred);
	EXPECT_TRUE(a.zt.isApprox(b.zt));
	EXPECT_TRUE(a.Pt.isApprox(b.Pt));
	EXPECT_TRUE(a.Pt.isApprox(a.Pt.transpose()));
	EXPECT_NEAR(a.zt(1), 0.2 / 16.03, 1e-12);
}

TEST(
	KalmanConfiguration,
	PreservesC172pTuning)
{
	std::filesystem::path root =
		std::filesystem::path(__FILE__).parent_path().parent_path().parent_path().parent_path();
	for (const char* name : {"lkf.json", "ekf.json"}) {
		std::ifstream file(root / "config/simulation/estimation/c172p" / name);
		ASSERT_TRUE(file.is_open());
		nlohmann::json config = nlohmann::json::parse(file);
		estimation::EstimationManager manager = json::parse_estimation_manager(config, true);
		ASSERT_TRUE(manager.linear_kalman_filter || manager.extended_kalman_filter);
		const estimation::KalmanFilterParameters& params = manager.linear_kalman_filter
			? static_cast<const estimation::KalmanFilterParameters&>(manager.linear_kalman_filter->params)
			: static_cast<const estimation::KalmanFilterParameters&>(manager.extended_kalman_filter->params);
		EXPECT_DOUBLE_EQ(params.Q(0, 0), 0.0000021271298);
		EXPECT_DOUBLE_EQ(params.R(0, 0), 0.062200547);
	}
}
