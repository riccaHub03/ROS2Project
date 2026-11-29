"""LLM review of the SAM 3 mask: geometry of the central zone, limits on the model's answer, fail-closed behaviour."""

import unittest

import numpy as np

from pipeline.common.report import StageError, StageReport
from pipeline.real import refine


def bar(h=100, w=300, rows=(40, 60), cols=(20, 280)):
    mask = np.zeros((h, w), bool)
    mask[rows[0]:rows[1], cols[0]:cols[1]] = True
    return mask


class GeometryTests(unittest.TestCase):
    def test_axis_follows_the_long_side_and_a_is_the_left_end(self):
        geo = refine.mask_axis(bar())
        self.assertAlmostEqual(geo["length_px"], 259, delta=2)
        self.assertLess(geo["end_a"][0], geo["end_b"][0])
        self.assertAlmostEqual(abs(geo["axis"][0]), 1.0, places=3)
        self.assertTrue(np.all((geo["t"] >= 0) & (geo["t"] <= 1)))
        np.testing.assert_allclose(refine.mask_axis(bar())["end_a"], geo["end_a"])      # deterministic labelling

    def test_vertical_instrument_gets_a_fixed_orientation(self):
        geo = refine.mask_axis(bar(h=300, w=100, rows=(20, 280), cols=(40, 60)))
        self.assertGreaterEqual(geo["axis"][1], 0.99)                                   # axis points down in the image

    def test_profile_shows_the_wide_end(self):
        mask = np.zeros((100, 300), bool)
        mask[30:70, 20:100] = True                  # wide part (handle-like) on the left
        mask[45:55, 100:280] = True                 # narrow shaft on the right
        profile = refine.slice_features(refine.mask_axis(mask), [])
        self.assertEqual(len(profile), refine.SLICES)
        self.assertGreater(profile[1]["width_rel"], 0.9)
        self.assertLess(profile[-2]["width_rel"], 0.4)

    def test_interval_keeps_only_the_central_pixels(self):
        mask = bar()
        geo = refine.mask_axis(mask)
        refined = refine.apply_interval(mask, geo, 0.35, 0.65)
        self.assertAlmostEqual(refined.sum() / mask.sum(), 0.30, delta=0.02)
        cols = np.nonzero(refined.any(axis=0))[0]
        self.assertGreater(cols.min(), 20 + 0.30 * 259)
        self.assertLess(cols.max(), 20 + 0.70 * 259)

    def test_tiny_mask_is_refused(self):
        with self.assertRaises(StageError):
            refine.mask_axis(bar(rows=(40, 42), cols=(20, 30)))


class HoleTests(unittest.TestCase):
    def test_finger_rings_show_up_as_holes_at_one_end(self):
        mask = np.zeros((120, 300), bool)
        mask[30:90, 20:80] = True                    # wide handle block...
        mask[45:75, 35:65] = False                   # ...with a finger hole
        mask[55:65, 80:280] = True                   # long thin shaft
        geo = refine.mask_axis(mask)
        holes = refine.mask_holes(mask, geo)
        self.assertEqual(len(holes), 1)
        self.assertLess(holes[0]["t_to"], 0.35)
        self.assertGreater(holes[0]["t_from"], 0.0)

    def test_a_solid_mask_has_no_holes(self):
        self.assertEqual(refine.mask_holes(bar(), refine.mask_axis(bar())), [])


class ZoneTests(unittest.TestCase):
    def test_zone_is_what_lies_between_the_regions_minus_the_margin(self):
        lo, hi = refine.derive_zone(0.30, 0.78, margin=0.03)
        self.assertAlmostEqual(lo, 0.33)
        self.assertAlmostEqual(hi, 0.75)

    def test_adjacent_regions_leave_no_zone(self):
        with self.assertRaisesRegex(StageError, "no grasp zone"):
            refine.derive_zone(0.50, 0.52, margin=0.03)

    def test_limits_cut_instead_of_shifting_into_an_excluded_region(self):
        lo, hi, limited = refine.limit_zone(0.05, 0.50)           # starts inside the edge margin
        self.assertAlmostEqual(lo, refine.EDGE)
        self.assertAlmostEqual(hi, 0.50)
        self.assertTrue(limited)

    def test_wide_zone_shrinks_around_its_centre_and_a_tiny_one_fails(self):
        lo, hi, limited = refine.limit_zone(0.16, 0.84)
        self.assertAlmostEqual(hi - lo, refine.MAX_KEEP)
        self.assertAlmostEqual((lo + hi) / 2, 0.5)
        with self.assertRaisesRegex(StageError, "too short"):
            refine.limit_zone(0.45, 0.50)

    def test_reasonable_zone_is_untouched(self):
        lo, hi, limited = refine.limit_zone(0.33, 0.75)
        self.assertEqual((round(lo, 3), round(hi, 3), limited), (0.33, 0.75, False))


class AnswerTests(unittest.TestCase):
    H, G, B = "handle", "grasp", "blade"
    good = {"segmentation_ok": True, "issues": "", "observations": "rings, hinge, jaws", "confidence": "high",
            "labels": ["handle"] * 3 + ["grasp"] * 4 + ["blade"] * 3}

    def test_valid_answer(self):
        answer = refine.parse_answer(dict(self.good))
        self.assertEqual(answer["labels"].count("grasp"), 4)
        self.assertTrue(answer["segmentation_ok"])

    def test_rejection_is_parsed_not_raised(self):
        answer = refine.parse_answer({"segmentation_ok": False, "issues": "two instruments", "observations": "", "confidence": "low"})
        self.assertFalse(answer["segmentation_ok"])
        self.assertIsNone(answer["labels"])

    def test_malformed_answers_fail_closed(self):
        for bad in ({}, {"segmentation_ok": "yes"}, {**self.good, "labels": ["handle"] * 9},
                    {**self.good, "labels": ["handle"] * 9 + ["tip"]}, {**self.good, "labels": None}, "not a dict"):
            with self.subTest(bad=bad), self.assertRaises(StageError):
                refine.parse_answer(bad)

    def test_unknown_confidence_is_normalised(self):
        self.assertEqual(refine.parse_answer({**self.good, "confidence": "sure"})["confidence"], "unknown")

    def test_the_response_schema_matches_the_contract(self):
        schema = refine.RESPONSE_SCHEMA
        self.assertEqual(schema["properties"]["labels"]["minItems"], refine.SLICES)
        self.assertEqual(schema["properties"]["labels"]["items"]["enum"], list(refine.LABELS))
        self.assertEqual(list(schema["properties"])[:3], ["segmentation_ok", "issues", "observations"])   # reason before labels


class FitTests(unittest.TestCase):
    NO_HOLES = [False] * 10

    def test_consistent_labels_are_returned_unchanged(self):
        votes = [["handle"] * 3 + ["grasp"] * 4 + ["blade"] * 3]
        fit = refine.fit_regions(votes, self.NO_HOLES)
        self.assertEqual((fit["end_a"], fit["end_b"], fit["a_slices"], fit["grasp_slices"], fit["b_slices"]), ("handle", "blade", 3, 4, 3))
        self.assertEqual(fit["mismatch"], 0.0)

    def test_isolated_wrong_labels_are_corrected_not_rejected(self):
        noisy = ["handle", "handle", "blade", "grasp", "grasp", "handle", "grasp", "blade", "blade", "blade"]
        fit = refine.fit_regions([noisy], self.NO_HOLES)
        self.assertEqual((fit["end_a"], fit["end_b"]), ("handle", "blade"))
        self.assertEqual(fit["labels"][0], "handle")
        self.assertEqual(fit["labels"][-1], "blade")
        self.assertGreater(fit["mismatch"], 0.0)
        self.assertLess(fit["mismatch"], refine.MAX_MISMATCH)

    def test_the_orientation_follows_the_labels(self):
        votes = [["blade"] * 2 + ["grasp"] * 5 + ["handle"] * 3]
        fit = refine.fit_regions(votes, self.NO_HOLES)
        self.assertEqual((fit["end_a"], fit["end_b"], fit["a_slices"]), ("blade", "handle", 2))

    def test_votes_are_summed_per_slice(self):
        a = ["handle"] * 3 + ["grasp"] * 4 + ["blade"] * 3
        b = ["handle"] * 2 + ["grasp"] * 5 + ["blade"] * 3
        fit = refine.fit_regions([a, b, a], self.NO_HOLES)                 # two votes against one: the majority split wins
        self.assertEqual(fit["a_slices"], 3)

    def test_finger_rings_pull_the_handle_over_them(self):
        votes = [["handle"] * 2 + ["grasp"] * 5 + ["blade"] * 3]
        holes = [False, False, True, True] + [False] * 6                   # rings measured in slices 2-3
        fit = refine.fit_regions(votes, holes)
        self.assertGreaterEqual(fit["a_slices"], 4)
        two = refine.fit_regions(votes * 2, holes)                         # a measured ring is not overruled by two answers either
        self.assertGreaterEqual(two["a_slices"], 4)

    def test_incoherent_labels_are_flagged_through_a_high_mismatch(self):
        votes = [["handle", "blade"] * 5]
        self.assertGreater(refine.fit_regions(votes, self.NO_HOLES)["mismatch"], refine.MAX_MISMATCH)

    def test_contradicting_answers_fall_back_to_the_self_consistent_one(self):
        coherent = ["handle"] * 5 + ["blade"] * 5
        opposite = ["blade"] * 5 + ["handle"] * 5                            # the other way round: the two answers contradict
        fit = refine.consensus_fit([opposite, coherent], self.NO_HOLES, ["low", "high"])
        self.assertEqual(fit["chosen_vote"], 1)                              # tie on self-consistency: the more confident wins
        self.assertLessEqual(fit["mismatch"], refine.MAX_MISMATCH)
        self.assertGreater(fit["merged_mismatch"], refine.MAX_MISMATCH)
        merged = refine.consensus_fit([coherent, coherent], self.NO_HOLES)
        self.assertIsNone(merged["chosen_vote"])

    def test_if_every_answer_is_incoherent_the_mismatch_stays_high(self):
        fit = refine.consensus_fit([["handle", "blade"] * 5, ["blade", "handle"] * 5], self.NO_HOLES)
        self.assertGreater(fit["mismatch"], refine.MAX_MISMATCH)

    @staticmethod
    def feats(widths, holes=()):
        return [{"slice": i, "width_rel": w, "fill_rel": 1.0, "has_hole": i in holes} for i, w in enumerate(widths)]

    def test_the_wider_end_is_the_handle_hint(self):
        scalpel = self.feats([1.0] * 7 + [0.62] * 3)                    # uniform handle, narrower neck + blade at B
        hints = refine.end_hints(scalpel)
        self.assertEqual((hints["taper_handle_end"], hints["handle_end_hint"]), ("A", "A"))
        self.assertEqual(refine.end_hints(scalpel[::-1])["handle_end_hint"], "B")
        self.assertIsNone(refine.end_hints(self.feats([1.0] * 10))["handle_end_hint"])        # no taper: no hint

    def test_rings_and_taper_that_disagree_give_no_hint(self):
        features = self.feats([0.5] * 8 + [1.0] * 2, holes=(0, 1))       # rings at A but the wide end is B
        self.assertIsNone(refine.end_hints(features)["handle_end_hint"])
        agree = self.feats([1.0, 1.0] + [0.4] * 8, holes=(0, 1))
        self.assertEqual(refine.end_hints(agree)["handle_end_hint"], "A")

    def test_a_consistent_but_reversed_model_is_overruled_by_the_measured_taper(self):
        reversed_vote = ["blade"] * 2 + ["grasp"] * 5 + ["handle"] * 3      # the 4B scalpel mistake: blade at the wide end
        fit = refine.consensus_fit([reversed_vote, reversed_vote], self.NO_HOLES, ["high", "high"], "A")
        self.assertEqual((fit["end_a"], fit["end_b"]), ("handle", "blade"))
        self.assertTrue(fit["overruled_model"])
        free = refine.consensus_fit([reversed_vote, reversed_vote], self.NO_HOLES, ["high", "high"], None)
        self.assertEqual((free["end_a"], free["end_b"]), ("blade", "handle"))
        self.assertFalse(free["overruled_model"])

    def test_a_correct_model_is_not_flagged_as_overruled(self):
        right = ["handle"] * 3 + ["grasp"] * 4 + ["blade"] * 3
        self.assertFalse(refine.consensus_fit([right], self.NO_HOLES, ["high"], "A")["overruled_model"])

    def test_width_steps_mark_the_neck(self):
        steps = refine.width_steps(self.feats([1.0] * 7 + [0.62] * 3))
        self.assertEqual([s["between_slices"] for s in steps], [[6, 7]])

    def test_the_blade_is_only_the_tip_even_if_the_model_labels_more(self):
        votes = [["handle"] * 2 + ["grasp"] * 4 + ["blade"] * 4]            # the model calls 40% of the length "blade"
        capped = refine.fit_regions(votes, self.NO_HOLES)                    # default: at most 30%
        self.assertEqual((capped["end_b"], capped["b_slices"]), ("blade", 3))
        free = refine.fit_regions(votes, self.NO_HOLES, max_blade=0.5)
        self.assertEqual(free["b_slices"], 4)

    def test_the_handle_is_capped_too_and_impossible_limits_are_relaxed(self):
        votes = [["handle"] * 6 + ["grasp"] * 2 + ["blade"] * 2]
        self.assertLessEqual(refine.fit_regions(votes, self.NO_HOLES)["a_slices"], 4)
        loose = refine.fit_regions(votes, self.NO_HOLES, max_handle=0.05, max_blade=0.05)
        self.assertGreaterEqual(loose["grasp_slices"], 2)                     # limits of 0 slices: relaxed, still a valid split

    def test_the_grasp_region_always_has_room(self):
        fit = refine.fit_regions([["handle"] * 5 + ["blade"] * 5], self.NO_HOLES)      # no grasp label at all
        self.assertGreaterEqual(fit["grasp_slices"], 2)

    def test_slice_features_mark_the_holes_and_widths(self):
        mask = np.zeros((120, 300), bool)
        mask[30:90, 20:80] = True
        mask[45:75, 35:65] = False
        mask[55:65, 80:280] = True
        geo = refine.mask_axis(mask)
        features = refine.slice_features(geo, refine.mask_holes(mask, geo))
        self.assertEqual(len(features), refine.SLICES)
        self.assertTrue(features[1]["has_hole"] or features[2]["has_hole"])
        self.assertFalse(features[-1]["has_hole"])
        self.assertGreater(features[1]["width_rel"], features[-2]["width_rel"])


class PromptTests(unittest.TestCase):
    def messages(self, image):
        geo = refine.mask_axis(bar())
        plan = StageReport("plan", data={"instruction": "Passami le forbici", "target_instrument": "vascular scissors"})
        seg = StageReport("real_segmentation", data={"confidence_score": 0.8, "num_instances": 3})
        return refine.build_messages("# REGOLE\nlama e impugnatura", plan, seg, refine.slice_features(geo, []), geo, image)

    def test_text_only_and_image_messages(self):
        text_only = self.messages(None)
        self.assertIsInstance(text_only[1]["content"], str)
        self.assertIn("REGOLE", text_only[0]["content"])
        self.assertIn("labels", text_only[0]["content"])
        self.assertIn("vascular scissors", text_only[1]["content"])
        self.assertIn("has_hole", text_only[1]["content"])
        with_image = self.messages("AAAA")
        self.assertEqual([p["type"] for p in with_image[1]["content"]], ["text", "image_url"])
        self.assertTrue(with_image[1]["content"][1]["image_url"]["url"].startswith("data:image/png;base64,"))

    def test_unreachable_llm_is_an_error_not_a_silent_fallback(self):
        with self.assertRaisesRegex(StageError, "--no-refine"):
            refine.ask_llm(self.messages(None), ["http://127.0.0.1:9/v1/chat/completions"], "qwen3.5:9b", 1.0)

    def test_native_messages_carry_the_image_separately(self):
        native = refine.to_native_messages(self.messages("AAAA"))
        self.assertEqual(native[1]["images"], ["AAAA"])
        self.assertIsInstance(native[1]["content"], str)
        self.assertNotIn("images", refine.to_native_messages(self.messages(None))[1])
        self.assertEqual(refine.native_chat_url("http://h:11434/v1/chat/completions"), "http://h:11434/api/chat")

    def test_the_default_rules_file_covers_blade_and_handle(self):
        text = refine.DEFAULT_RULES.read_text(encoding="utf-8").lower()
        for word in ("lama", "impugnatura", "zona di presa", "segmentation_ok"):
            self.assertIn(word, text)
        self.assertNotRegex(text, r"tra \*{0,2}0[.,]\d+", "no numeric hint ranges in the default rules")


if __name__ == "__main__":
    unittest.main()
