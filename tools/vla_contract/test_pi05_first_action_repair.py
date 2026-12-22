"""首动作加强监督不得改变评估目标、总权重或掩码语义。"""
import unittest
import numpy as np
import jax
import jax.numpy as jnp
from piper_masked_training import masked_mse, weight_first_action_loss


class FirstActionRepairTests(unittest.TestCase):
    def test_first_action_gets_eight_times_future_gradient_with_normalized_total(self):
        losses=jnp.ones((2,16),jnp.float32)
        weighted=weight_first_action_loss(losses,8.,train=True)
        self.assertAlmostEqual(float(weighted.mean()),1.,places=6)
        gradient=jax.grad(lambda values:weight_first_action_loss(values,8.,train=True).mean())(losses)
        np.testing.assert_allclose(gradient[:,0],gradient[:,1]*8,rtol=1e-6)
        only_first=jnp.zeros((1,16)).at[0,0].set(1.)
        self.assertAlmostEqual(float(weight_first_action_loss(only_first,8.,train=True).mean()),8/23,places=6)

    def test_validation_and_legacy_training_are_exactly_unchanged(self):
        losses=jnp.arange(48,dtype=jnp.float32).reshape(3,16)/7
        np.testing.assert_array_equal(weight_first_action_loss(losses,8.,train=False),losses)
        np.testing.assert_array_equal(weight_first_action_loss(losses,1.,train=True),losses)

    def test_unknown_dimensions_stay_without_gradient_after_weighting(self):
        target=jnp.zeros((2,16,32));mask=jnp.zeros(target.shape,dtype=bool).at[...,:16].set(True)
        prediction=jnp.ones_like(target).at[...,16:].set(123.)
        loss=lambda p:weight_first_action_loss(masked_mse(p,target,mask),8.,train=True).mean()
        gradient=jax.grad(loss)(prediction)
        np.testing.assert_array_equal(gradient[...,16:],0.)
        self.assertAlmostEqual(float(loss(prediction)),1.,places=6)

    def test_invalid_weight_is_rejected(self):
        for value in (0.,-1.,float('nan'),float('inf')):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):weight_first_action_loss(jnp.ones((1,16)),value,train=True)


if __name__=='__main__':unittest.main()
